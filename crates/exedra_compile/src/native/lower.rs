// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Native construction of constructive recipes.

use super::{NativeSource, placement::Chain};
use alloc::{
    boxed::Box,
    collections::{BTreeMap, BTreeSet},
    sync::Arc,
    vec::Vec,
};
use exedra_analytic::{
    End,
    body::{Body, BodyError, EdgeGeometry, FaceId, ValidationPolicy},
    extrusion::{AxialFinishError, Extrusion, ExtrusionError, FRAME_TOLERANCE, FaceRole, Pocket},
    geometry::{Curve, GeometryError, Surface},
    halfspace::{
        ClipError, ClipOutcome, ClipPolicy, ClipReport, HalfSpace, intersect_half_space_with_roles,
    },
    loft::{Loft, LoftError, LoftPolicy},
    machining::{
        BoreDepth, BoreError, BoreReport, BoreStep, BoreTool, CylinderTool, FaceChange,
        MachiningError, MachiningPolicy, MachiningReport, PassageError, PassageReport,
        subtract_bore_with_roles, subtract_parallel_passages_with_roles,
        subtract_through_cylinder_with_roles,
    },
    rectilinear::{
        BooleanOperation, FaceRefusal, Operand, RectilinearError, RectilinearPolicy,
        RectilinearReport, boolean_rectilinear,
    },
    revolve::{Revolution, RevolutionError},
    sweep::{Sweep, SweepError},
};
use exedra_constructive::{
    axial_finish,
    ir::{
        BoreEnd, CapMode, CornerFinish, CsgOp, ExtrusionEnd, LoftPolicy as Interpolation, NodeId,
        NodeKind, Placement3, Plane3, PlaneSide, ProfileId, Recipe,
    },
    profile::ToProfileError,
    section_law::SectionLaw,
    source_map::SurfaceOrigin,
    tessellate::Feature,
    workplane::{SurfaceSelector, WorkplaneAttachment, WorkplaneError, WorkplanePolicy},
};
use exedra_curves::profile::{CornerTreatment, Profile, ProfilePolicy, SegTag};
use exedra_math::{FrameError, add, dot, norm, normalize, scale, sub};

/// What lowering holds a recipe's native constructions to.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NativeLoweringPolicy {
    /// Validation of every profile.
    pub profile: ProfilePolicy,
    /// How nearly an attachment's projection may lie in its face's plane,
    /// and its X along the face's normal, as mesh evaluation's policy says.
    pub workplane: WorkplanePolicy,
    /// Limits of exact Booleans of axis-aligned bodies.
    pub boolean: RectilinearPolicy,
    /// Clearances of exact through cuts, bores and passages.
    pub machining: MachiningPolicy,
    /// Gap and vertex clearance of exact plane cuts.
    pub clip: ClipPolicy,
    /// How deeply Boolean operands and attachment supports may nest, so
    /// that lowering a hostile recipe ends in a refusal, not an exhausted
    /// stack.
    pub max_depth: u32,
}

impl NativeLoweringPolicy {
    /// The machining policy, with `clearance`, where a node authors one,
    /// in place of its separation.
    fn machining_with(&self, clearance: Option<f64>) -> MachiningPolicy {
        MachiningPolicy {
            separation: clearance.unwrap_or(self.machining.separation),
            ..self.machining
        }
    }

    /// Profiles validated under `profile`, the default workplane, Boolean,
    /// machining and plane cut policies, and nesting 64 deep.
    #[must_use]
    pub fn new(profile: ProfilePolicy) -> Self {
        Self {
            profile,
            workplane: WorkplanePolicy::default(),
            boolean: RectilinearPolicy::default(),
            machining: MachiningPolicy::default(),
            clip: ClipPolicy::default(),
            max_depth: 64,
        }
    }
}

/// Why a recipe has no native construction.
///
/// Lowering never drops what a recipe asks for: a node it cannot build
/// exactly, or a request native construction would not honor, is refused by
/// name rather than approximated or left out.
#[derive(Clone, Debug, PartialEq)]
#[non_exhaustive]
pub enum NativeLoweringError {
    /// The node's operation, as its kind in the recipe names it, has no
    /// native construction.
    Unsupported {
        /// The node.
        node: NodeId,
    },
    /// The node asks for something its native construction would not keep.
    Unkept {
        /// The node.
        node: NodeId,
        /// What would be lost.
        request: UnkeptRequest,
    },
    /// The node's profile has no shared form under the policy.
    Profile {
        /// The node.
        node: NodeId,
        /// Why.
        error: ToProfileError,
    },
    /// The extrusion refused its parameters.
    Extrusion {
        /// The node.
        node: NodeId,
        /// Why.
        error: ExtrusionError,
    },
    /// The revolution refused its parameters.
    Revolution {
        /// The node.
        node: NodeId,
        /// Why.
        error: RevolutionError,
    },
    /// The sweep refused its parameters.
    Sweep {
        /// The node.
        node: NodeId,
        /// Why.
        error: SweepError,
    },
    /// The loft refused its sections, including a section's profile.
    Loft {
        /// The node.
        node: NodeId,
        /// Why.
        error: LoftError<ToProfileError>,
    },
    /// The plane cut refused its child.
    PlaneCut {
        /// The node.
        node: NodeId,
        /// Why.
        error: ClipError,
    },
    /// The axial finish selects no corners of its extrusion, refused for
    /// the reason mesh evaluation gives.
    FinishSelection {
        /// The node.
        node: NodeId,
        /// Why.
        error: axial_finish::AxialFinishError,
    },
    /// The axial finish refused its extrusion's corners.
    AxialFinish {
        /// The node.
        node: NodeId,
        /// Why.
        error: AxialFinishError,
    },
    /// The bore could not be cut.
    Bore {
        /// The node.
        node: NodeId,
        /// Why.
        error: BoreError,
    },
    /// The passages could not be cut.
    Passages {
        /// The node.
        node: NodeId,
        /// Why.
        error: PassageError,
    },
    /// The node's exact result has no material. Mesh evaluation emits no
    /// body for it, and a native source is one solid.
    Empty {
        /// The node.
        node: NodeId,
    },
    /// A Boolean's operand could not be combined natively.
    Boolean {
        /// The Boolean node.
        node: NodeId,
        /// The operand that could not be combined with those before it.
        operand: usize,
        /// Why.
        error: NativeBooleanError,
    },
    /// The transform, composed with those above it, is not rigid: it
    /// scales, shears or reflects, and native constructions are placed
    /// only rigidly.
    Transform {
        /// The transform node.
        node: NodeId,
        /// Why the composed placement is no rigid frame, under the
        /// analytic frame tolerance.
        error: FrameError,
    },
    /// Boolean operands or attachment supports nest more deeply than the
    /// policy allows, or a node stands on more placements, transforms and
    /// supports' faces that do not compose exactly, than its depth.
    Depth {
        /// The node one level too deep.
        node: NodeId,
        /// The policy's limit.
        maximum: u32,
    },
    /// The attachment's surface could not be resolved on its native
    /// support, for the reason mesh evaluation would give.
    Attachment {
        /// The attaching node.
        node: NodeId,
        /// Why.
        error: WorkplaneError,
    },
}

/// What a node asks for that its native construction would not keep.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum UnkeptRequest {
    /// A material binding, which native bodies do not carry.
    Material,
    /// A surface chart, which native bodies do not carry.
    SurfaceChart,
    /// An authored issue, which native bodies do not carry.
    Issue,
    /// Open caps, where native solids are closed.
    OpenCaps,
    /// A sweep's varying section, where native sweeps keep it constant.
    SectionLaw,
    /// A loft's smooth interpolation, where native lofts are ruled.
    SmoothInterpolation,
    /// An attachment's region selection, which names mesh regions that
    /// native faces lack.
    RegionSelection,
    /// The surface an attachment selects, which a Boolean merged into one
    /// native face with others, keeping no boundary between them.
    MergedSurface,
}

impl core::fmt::Display for UnkeptRequest {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::Material => "material",
            Self::SurfaceChart => "surface chart",
            Self::Issue => "issue",
            Self::OpenCaps => "open caps",
            Self::SectionLaw => "varying section",
            Self::SmoothInterpolation => "smooth interpolation",
            Self::RegionSelection => "region selection",
            Self::MergedSurface => "surface merged with others",
        })
    }
}

impl core::fmt::Display for NativeLoweringError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::Unsupported { node } => {
                write!(
                    f,
                    "node {}: its operation has no native construction",
                    node.0
                )
            }
            Self::Unkept { node, request } => write!(
                f,
                "node {}: native construction would not keep its {request}",
                node.0
            ),
            Self::Profile { node, error } => write!(f, "node {}: {error}", node.0),
            Self::Extrusion { node, error } => write!(f, "node {}: {error}", node.0),
            Self::Revolution { node, error } => write!(f, "node {}: {error}", node.0),
            Self::Sweep { node, error } => write!(f, "node {}: {error}", node.0),
            Self::Loft { node, error } => write!(f, "node {}: {error}", node.0),
            Self::Attachment { node, error } => write!(f, "node {}: {error}", node.0),
            Self::Transform { node, error } => {
                write!(f, "node {}: the transform is not rigid: {error}", node.0)
            }
            Self::PlaneCut { node, error } => write!(f, "node {}: {error}", node.0),
            Self::Bore { node, error } => write!(f, "node {}: {error}", node.0),
            Self::FinishSelection { node, error } => write!(f, "node {}: {error}", node.0),
            Self::AxialFinish { node, error } => write!(f, "node {}: {error}", node.0),
            Self::Passages { node, error } => write!(f, "node {}: {error}", node.0),
            Self::Empty { node } => write!(f, "node {}: the exact result is empty", node.0),
            Self::Depth { node, maximum } => {
                write!(f, "node {}: nested more than {maximum} deep", node.0)
            }
            Self::Boolean {
                node,
                operand,
                error,
            } => write!(f, "node {}: operand {operand}: {error}", node.0),
        }
    }
}

impl core::error::Error for NativeLoweringError {
    fn source(&self) -> Option<&(dyn core::error::Error + 'static)> {
        match self {
            Self::Unsupported { .. }
            | Self::Unkept { .. }
            | Self::Depth { .. }
            | Self::Empty { .. } => None,
            Self::Profile { error, .. } => Some(error),
            Self::Extrusion { error, .. } => Some(error),
            Self::Revolution { error, .. } => Some(error),
            Self::Sweep { error, .. } => Some(error),
            Self::Loft { error, .. } => Some(error),
            Self::Attachment { error, .. } => Some(error),
            Self::Transform { error, .. } => Some(error),
            Self::FinishSelection { error, .. } => Some(error),
            Self::PlaneCut { error, .. } => Some(error),
            Self::Bore { error, .. } => Some(error),
            Self::AxialFinish { error, .. } => Some(error),
            Self::Passages { error, .. } => Some(error),
            Self::Boolean { error, .. } => Some(error),
        }
    }
}

/// Why a Boolean has no exact native result.
///
/// Natively, a Boolean is exact on axis-aligned bodies, and a difference
/// also where the cutter is a circular extrusion passing through the base.
#[derive(Clone, Debug, PartialEq)]
#[non_exhaustive]
pub enum NativeBooleanError {
    /// The operand's axes are not exactly those of the operands before
    /// it, each possibly reversed, so an exact axis-aligned arrangement
    /// cannot combine them.
    Orientation,
    /// The axis-aligned arrangement refused the operands.
    Rectilinear(RectilinearError),
    /// The through cut refused the cutter.
    Machining(MachiningError),
    /// Moving the operand into the others' frame refused its geometry.
    Geometry(GeometryError),
    /// The operand, moved into the others' frame, is no valid body: its
    /// translation rounded it apart by more than the arrangement's gap.
    Moved(BodyError),
    /// The exact result has no material.
    Empty,
}

impl core::fmt::Display for NativeBooleanError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::Orientation => write!(f, "operands are oriented differently"),
            Self::Rectilinear(error) => error.fmt(f),
            Self::Machining(error) => error.fmt(f),
            Self::Geometry(error) => error.fmt(f),
            Self::Moved(error) => write!(f, "the operand, moved, is no valid body: {error}"),
            Self::Empty => write!(f, "the exact result is empty"),
        }
    }
}

impl core::error::Error for NativeBooleanError {}

/// A recipe built natively, with what lowering did to build it.
#[derive(Clone, Debug)]
#[non_exhaustive]
pub struct LoweredRecipe {
    /// The built solid.
    pub source: NativeSource,
    /// The origin of each face a surface selector can name, ordered by
    /// face: caps, pocket floors, bore shoulders and floors and plane cut
    /// caps, followed through every later
    /// operation, under the labels of the nodes that generated them, as
    /// mesh evaluation records them. A face that merges surfaces of
    /// several operands appears once for each.
    pub surfaces: Vec<(FaceId, SurfaceOrigin)>,
    /// The faces, ordered, where a Boolean merged surfaces of different
    /// origins, or one a selector names with others: a native face keeps
    /// no boundary between them, so it cannot stand for any one of them.
    pub merged: Vec<FaceId>,
    /// Each native operation that built the solid, in order. An
    /// attachment's support is not emitted, so the operations that built
    /// it are not among them; a subtree several nodes share at one depth,
    /// whether as operands or as supports, is built once, so its
    /// operations appear once.
    pub operations: Vec<NativeOperation>,
}

/// One native operation that combined or cut natively built bodies, with
/// the analytic report of what it did.
///
/// Face, edge and vertex IDs in a report are local to that operation's
/// input and output bodies, and geometry is in the frame of the body it
/// cut or the first operand it combined; later operations renumber them.
#[derive(Clone, Debug, PartialEq)]
#[non_exhaustive]
pub enum NativeOperation {
    /// A Boolean operand arranged exactly with those before it.
    Arrangement {
        /// The Boolean node.
        node: NodeId,
        /// The operand.
        operand: usize,
        /// What the arrangement did.
        report: RectilinearReport,
    },
    /// A difference's operand cut through those before it as the cylinder
    /// it sweeps.
    ThroughCut {
        /// The Boolean node.
        node: NodeId,
        /// The operand.
        operand: usize,
        /// The cylinder, in the first operand's frame.
        tool: CylinderTool,
        /// What the cut did.
        report: MachiningReport,
    },
    /// A lone passage cut through a body, as a through cut, which also
    /// leaves the faces it crosses obliquely.
    Passage {
        /// The passages node.
        node: NodeId,
        /// The passage's cylinder, in the cut body's frame.
        tool: CylinderTool,
        /// What the cut did.
        report: MachiningReport,
    },
    /// A bore drilled into a body.
    Bore {
        /// The bore node.
        node: NodeId,
        /// The bore, in the drilled body's frame.
        tool: BoreTool,
        /// What the bore did.
        report: BoreReport,
    },
    /// Parallel passages cut through a body together.
    Passages {
        /// The passages node.
        node: NodeId,
        /// The passages' cylinders, in the cut body's frame.
        tools: Vec<CylinderTool>,
        /// What the cut did.
        report: PassageReport,
    },
    /// A body cut by a plane, keeping the half the recipe asks for.
    PlaneCut {
        /// The plane cut node.
        node: NodeId,
        /// The material kept, in the cut body's frame.
        halfspace: HalfSpace,
        /// What the cut did.
        report: ClipReport,
    },
}

impl NativeSource {
    /// The recipe's root built natively, so that its measures, selections
    /// and exchange are exact: an extrusion of a profile with any pockets
    /// cut into it, a revolution, a constant-section sweep or a ruled loft,
    /// under any rigid transforms, placed on a workplane attached to another
    /// such solid's cap or pocket floor, which is not emitted, combined by
    /// Booleans that are exact on axis-aligned bodies or cut circular
    /// extrusions through them, drilled by bores and passages, and cut by
    /// planes where they are convex polyhedra. Profiles are validated under `policy`;
    /// segment tags become the solid's face tags.
    ///
    /// Lowering is the caller's explicit choice. A caller that requires
    /// exact geometry propagates the refusal; one that prefers it falls back
    /// to [`crate::PartSource::Recipe`], whose mesh evaluation covers every
    /// node. The node that produced the body, as mesh evaluation attributes
    /// it, lends it its source label, by which a snapshot resolves it.
    ///
    /// ```
    /// use exedra_compile::{NativeLoweringPolicy, NativeSource};
    /// use exedra_constructive::{builders, ir::{CapMode, NodeKind, Placement3, RecipeBuilder}};
    /// use exedra_curves::profile::ProfilePolicy;
    /// let mut builder = RecipeBuilder::new();
    /// let disk = builder.add_profile(builders::circle(5.0)?);
    /// let root = builder.add_node(NodeKind::Extrude {
    ///     profile: disk,
    ///     placement: Placement3::IDENTITY,
    ///     height: 3.0,
    ///     caps: CapMode::Both,
    /// })?;
    /// let policy = NativeLoweringPolicy::new(ProfilePolicy::new(1e-9));
    /// let native = NativeSource::from_recipe(&builder.finish(root)?, &policy)?;
    /// assert!(native.as_extrusion().is_some());
    /// # Ok::<(), Box<dyn core::error::Error>>(())
    /// ```
    ///
    /// # Errors
    ///
    /// Returns the first node, from the root down, that has no native
    /// construction, asks for something it would not keep, is a transform
    /// that is not rigid, or whose construction refuses its parameters.
    pub fn from_recipe(
        recipe: &Recipe,
        policy: &NativeLoweringPolicy,
    ) -> Result<Self, NativeLoweringError> {
        Self::lower_recipe(recipe, policy).map(|lowered| lowered.source)
    }

    /// The recipe's root built natively as [`Self::from_recipe`] builds it,
    /// with the origins of its caps and floors and the operations that
    /// combined and cut its bodies.
    ///
    /// # Errors
    ///
    /// As [`Self::from_recipe`].
    pub fn lower_recipe(
        recipe: &Recipe,
        policy: &NativeLoweringPolicy,
    ) -> Result<LoweredRecipe, NativeLoweringError> {
        let mut work = Work::default();
        let lowered = lower(recipe, recipe.root(), policy, 0, &mut work)?;
        let operations = work.operations((recipe.root(), 0));
        let mut surfaces = lowered.surfaces;
        surfaces.sort_by_key(|(face, _)| face.0);
        let mut merged = lowered.merged;
        merged.sort_unstable_by_key(|face| face.0);
        Ok(LoweredRecipe {
            source: match recipe.source_of(lowered.producer) {
                Some(label) => lowered.source.labelled(label),
                None => lowered.source,
            },
            surfaces,
            merged,
            operations,
        })
    }
}

/// A natively built subtree, with the node that produced its body, as
/// mesh evaluation attributes the body, the origins of the faces a
/// selector can name, and the faces that merge surfaces.
#[derive(Clone)]
struct Lowered {
    source: NativeSource,
    producer: NodeId,
    surfaces: Vec<(FaceId, SurfaceOrigin)>,
    merged: Vec<FaceId>,
    /// Where the body's coordinates lie in those of the node that built
    /// it, exactly.
    chain: Chain,
}

/// What building one recipe has done: each subtree built so far, by node
/// and the depth it was reached at, with the steps that built it, and the
/// steps of the subtrees being built now, innermost last.
///
/// A recipe is a graph, and a node several others share at one depth, as
/// both operands of a union of a node with itself, or a solid that is both
/// a union's operand and the support of a solid attached to it, is built
/// once: building it again for each path would take time exponential in
/// the graph's depth. Its steps are kept with it, so that a solid built
/// from it reports its operations, once, wherever it was first built.
#[derive(Default)]
struct Work {
    built: BTreeMap<Key, Built>,
    building: Vec<Vec<Record>>,
}

/// A subtree's node and the depth it was reached at.
type Key = (NodeId, u32);

/// A built subtree, and the steps that built it, in order.
struct Built {
    lowered: Lowered,
    steps: Vec<Record>,
}

/// One step of building a subtree: an operation, or a subtree it is built
/// from, whose own steps come in its place.
enum Record {
    Operation(Box<NativeOperation>),
    Subtree(Key),
}

impl Work {
    /// Records an operation of the subtree being built.
    fn push(&mut self, operation: NativeOperation) {
        if let Some(steps) = self.building.last_mut() {
            steps.push(Record::Operation(Box::new(operation)));
        }
    }

    /// The operations that built the subtree `key`, in order, each subtree
    /// it shares with others reported once.
    fn operations(&self, key: Key) -> Vec<NativeOperation> {
        let mut operations = Vec::new();
        let mut reported = BTreeSet::new();
        // Steps still to report, as a stack of each subtree's remaining
        // steps, so that a deep recipe takes no deep recursion here.
        let mut pending = alloc::vec![self.built[&key].steps.iter()];
        reported.insert(key);
        while let Some(steps) = pending.last_mut() {
            match steps.next() {
                None => {
                    pending.pop();
                }
                Some(Record::Operation(operation)) => operations.push((**operation).clone()),
                Some(Record::Subtree(key)) => {
                    if reported.insert(*key) {
                        pending.push(self.built[key].steps.iter());
                    }
                }
            }
        }
        operations
    }
}

/// Node `id` built natively at `depth`, or as it was already built there,
/// recorded as a step of the subtree being built. Keyed by depth too, so
/// that how deeply a path nests is checked along every path, as without
/// sharing.
fn lower(
    recipe: &Recipe,
    id: NodeId,
    policy: &NativeLoweringPolicy,
    depth: u32,
    work: &mut Work,
) -> Result<Lowered, NativeLoweringError> {
    let key = (id, depth);
    if !work.built.contains_key(&key) {
        work.building.push(Vec::new());
        let lowered = lower_node(recipe, id, policy, depth, work)
            .and_then(|lowered| bounded(&lowered.chain, id, policy).map(|()| lowered));
        let steps = work.building.pop().expect("pushed above");
        work.built.insert(
            key,
            Built {
                lowered: lowered?,
                steps,
            },
        );
    }
    if let Some(steps) = work.building.last_mut() {
        steps.push(Record::Subtree(key));
    }
    Ok(work.built[&key].lowered.clone())
}

/// Refuses a chain of more placements than the policy's depth, as `node`
/// nesting too deeply. Placements that compose exactly merge, but a recipe
/// can turn a node again and again, or stand a node on itself again and
/// again, each time on all the placements below, and every relation walks
/// the chain.
fn bounded(
    chain: &Chain,
    node: NodeId,
    policy: &NativeLoweringPolicy,
) -> Result<(), NativeLoweringError> {
    if chain.len() > policy.max_depth as usize {
        return Err(NativeLoweringError::Depth {
            node,
            maximum: policy.max_depth,
        });
    }
    Ok(())
}

/// [`lower`] for a support, which is not emitted: what built it is not a
/// step of what is attached to it.
fn lower_support(
    recipe: &Recipe,
    id: NodeId,
    policy: &NativeLoweringPolicy,
    depth: u32,
    work: &mut Work,
) -> Result<Lowered, NativeLoweringError> {
    let lowered = lower(recipe, id, policy, depth, work)?;
    if let Some(steps) = work.building.last_mut() {
        steps.pop();
    }
    Ok(lowered)
}

fn lower_node(
    recipe: &Recipe,
    mut id: NodeId,
    policy: &NativeLoweringPolicy,
    depth: u32,
    operations: &mut Work,
) -> Result<Lowered, NativeLoweringError> {
    if depth > policy.max_depth {
        return Err(NativeLoweringError::Depth {
            node: id,
            maximum: policy.max_depth,
        });
    }
    // Recursion passes through here, so each node's construction is built
    // in a function of its own, off the recursive path's stack.
    let mut outer = Placement3::IDENTITY;
    // Where the node lies on the support it was last attached to, exactly.
    // Where the node's coordinates lie in those it is built in, exactly.
    let mut chain = Chain::default();
    // Pockets and axial finishes met on the way down, outermost first.
    let mut pockets = Vec::new();
    let mut finishes = Vec::new();
    loop {
        let node = recipe.node(id).expect("a recipe's nodes resolve");
        let unkept = |request| Err(NativeLoweringError::Unkept { node: id, request });
        if node.material.is_some() {
            return unkept(UnkeptRequest::Material);
        }
        if node.surface_chart.is_some() {
            return unkept(UnkeptRequest::SurfaceChart);
        }
        if node.issue.is_some() {
            return unkept(UnkeptRequest::Issue);
        }
        let lowered =
            |child, operations: &mut Work| lower(recipe, child, policy, depth + 1, operations);
        let here = Located {
            recipe,
            id,
            outer,
            chain: &chain,
        };
        match &node.kind {
            NodeKind::Transform { child, xf } => {
                outer = outer * *xf;
                // Every construction below is placed by `outer`, and a
                // body is moved only rigidly, so a scale or reflection is
                // refused here, by the node that asks for it.
                let column = |k: usize| outer.rows.map(|row| row[k]);
                Placement3::try_from_orthonormal_axes(
                    column(0),
                    column(1),
                    column(2),
                    column(3),
                    FRAME_TOLERANCE,
                )
                .map_err(|error| NativeLoweringError::Transform { node: id, error })?;
                chain.push(*xf);
                bounded(&chain, id, policy)?;
                id = *child;
            }
            NodeKind::OnWorkplane {
                support,
                child,
                attachment,
            } => {
                if matches!(
                    attachment.surface,
                    SurfaceSelector::Region(_) | SurfaceSelector::OperandRegion(_)
                ) {
                    // Regions are mesh attributes, which native faces lack.
                    return unkept(UnkeptRequest::RegionSelection);
                }
                // The support stands in this node's coordinates, unemitted,
                // so what built it did not build this node's solid.
                let support = lower_support(recipe, *support, policy, depth + 1, operations)?;
                let (frame, local) = attach(recipe, id, &support, attachment, &policy.workplane)?;
                // The child stands on the face, in the support's own
                // coordinates, wherever those lie.
                chain = chain.and(&support.chain).then(local);
                bounded(&chain, id, policy)?;
                outer = outer * frame;
                id = *child;
            }
            NodeKind::Pocket {
                base,
                profile,
                end,
                depth,
                tag,
            } => {
                let end = match end {
                    ExtrusionEnd::Start => End::Start,
                    ExtrusionEnd::End => End::End,
                };
                pockets.push((id, here.profile(*profile, policy)?, end, *depth, *tag));
                id = *base;
            }
            NodeKind::AxialFinish {
                base,
                tag,
                finish,
                transition,
            } => {
                finishes.push((id, *tag, *finish, *transition));
                id = *base;
            }
            NodeKind::PlaneCut {
                child,
                plane,
                side,
                cap,
            } => {
                // The cap's region is a mesh attribute, as every native
                // face's is; its material would be lost.
                if cap.material.is_some() {
                    return unkept(UnkeptRequest::Material);
                }
                let child = lowered(*child, operations)?;
                return here.cut(child, *plane, *side, cap.tag, policy, operations);
            }
            NodeKind::Bore {
                base,
                entry,
                direction,
                steps,
                tag,
                clearance,
            } => {
                let base = lowered(*base, operations)?;
                let machining = policy.machining_with(*clearance);
                let axis = [*entry, *direction];
                return here.bored(base, axis, steps, *tag, &machining, operations);
            }
            NodeKind::Passages {
                base,
                passages,
                tag,
                clearance,
            } => {
                let base = lowered(*base, operations)?;
                let machining = policy.machining_with(*clearance);
                return here.passed(base, passages, *tag, &machining, operations);
            }
            NodeKind::Csg { op, operands } => {
                return here.combined(*op, operands, policy, depth, operations);
            }
            NodeKind::Extrude { .. }
            | NodeKind::Revolve { .. }
            | NodeKind::Sweep { .. }
            | NodeKind::Loft { .. } => return here.leaf(&finishes, pockets, policy),
            _ => return Err(NativeLoweringError::Unsupported { node: id }),
        }
    }
}

/// A pocket met on the way down to its extrusion: its node, region, end,
/// depth and tag.
type PocketNode = (NodeId, Profile, End, f64, Option<SegTag>);

/// An axial finish met on the way down to its extrusion: its node, the
/// tag its corners lie between, its treatment and its transition tag.
type FinishNode = (NodeId, SegTag, CornerFinish, Option<SegTag>);

/// A node being lowered, under the transforms above it.
#[derive(Clone, Copy)]
struct Located<'r> {
    recipe: &'r Recipe,
    id: NodeId,
    outer: Placement3,
    /// Where the node's coordinates lie in those it is built in.
    chain: &'r Chain,
}

impl Located<'_> {
    fn unkept(self, request: UnkeptRequest) -> NativeLoweringError {
        NativeLoweringError::Unkept {
            node: self.id,
            request,
        }
    }

    fn label(self) -> Option<Arc<str>> {
        self.recipe.source_of(self.id).map(Arc::from)
    }

    /// The shared form of one of the recipe's profiles.
    fn profile(
        self,
        profile: ProfileId,
        policy: &NativeLoweringPolicy,
    ) -> Result<Profile, NativeLoweringError> {
        self.recipe
            .profile(profile)
            .expect("a recipe's profiles resolve")
            .to_profile(&policy.profile)
            .map_err(|error| NativeLoweringError::Profile {
                node: self.id,
                error,
            })
    }

    /// A leaf built natively, with any axial finishes and pockets met
    /// above it applied, innermost first, and its caps and floors under
    /// their nodes' labels.
    #[inline(never)]
    fn leaf(
        self,
        finishes: &[FinishNode],
        pockets: Vec<PocketNode>,
        policy: &NativeLoweringPolicy,
    ) -> Result<Lowered, NativeLoweringError> {
        let Self {
            recipe, id, outer, ..
        } = self;
        let mut floors = Vec::new();
        let kind = &recipe.node(id).expect("a recipe's nodes resolve").kind;
        let source = match kind {
            NodeKind::Extrude {
                profile,
                placement,
                height,
                caps,
            } => {
                if *caps != CapMode::Both {
                    return Err(self.unkept(UnkeptRequest::OpenCaps));
                }
                let mut solid =
                    Extrusion::new(self.profile(*profile, policy)?, outer * *placement, *height)
                        .map_err(|error| NativeLoweringError::Extrusion { node: id, error })?;
                for &(node, tag, finish, transition) in finishes.iter().rev() {
                    let corners: Vec<_> = solid
                        .profile_axial_edges_tagged(tag)
                        .map(|(edge, _)| edge)
                        .collect();
                    if corners.is_empty() {
                        return Err(NativeLoweringError::FinishSelection {
                            node,
                            error: axial_finish::AxialFinishError::NoCorners { tag },
                        });
                    }
                    // The treatment mesh evaluation gives the profile.
                    let treatment = match finish {
                        CornerFinish::Fillet { radius } => CornerTreatment::fillet(radius),
                        CornerFinish::Chamfer { distance } => CornerTreatment::chamfer(distance),
                    }
                    .tagged(transition.unwrap_or(tag));
                    solid = solid
                        .with_axial_corners(corners, treatment, &policy.profile)
                        .map_err(|error| NativeLoweringError::AxialFinish { node, error })?
                        .solid;
                }
                for (index, (node, region, end, depth, tag)) in
                    pockets.iter().rev().cloned().enumerate()
                {
                    let refused = |error| NativeLoweringError::Extrusion { node, error };
                    let mut pocket =
                        Pocket::from_profile(&region, end, depth).map_err(|error| {
                            refused(ExtrusionError::Pocket {
                                pocket: index,
                                error,
                            })
                        })?;
                    pocket.tag = tag;
                    solid = solid
                        .with_pocket(pocket, &policy.profile)
                        .map_err(refused)?;
                }
                // Each pocket renumbers the faces, so floors are found once
                // all are cut.
                for (index, (node, ..)) in pockets.iter().rev().enumerate() {
                    let at = solid
                        .body()
                        .faces()
                        .iter()
                        .position(|face| face.role == FaceRole::Floor { pocket: index })
                        .expect("every pocket has a floor");
                    let face = FaceId(u32::try_from(at).expect("native face ids fit u32"));
                    let source = recipe.source_of(*node).map(Arc::from);
                    let feature = Feature::PocketFloor;
                    floors.push((face, SurfaceOrigin { feature, source }));
                }
                NativeSource::from(solid)
            }
            NodeKind::Revolve {
                profile,
                placement,
                sweep,
                caps,
            } => {
                if *caps != CapMode::Both {
                    return Err(self.unkept(UnkeptRequest::OpenCaps));
                }
                Revolution::new(self.profile(*profile, policy)?, outer * *placement, *sweep)
                    .map(NativeSource::from)
                    .map_err(|error| NativeLoweringError::Revolution { node: id, error })?
            }
            NodeKind::Sweep {
                profile,
                path,
                section,
                caps,
            } => {
                if *caps != CapMode::Both {
                    return Err(self.unkept(UnkeptRequest::OpenCaps));
                }
                if *section != SectionLaw::IDENTITY {
                    return Err(self.unkept(UnkeptRequest::SectionLaw));
                }
                Sweep::new(self.profile(*profile, policy)?, path, outer)
                    .map(NativeSource::from)
                    .map_err(|error| NativeLoweringError::Sweep { node: id, error })?
            }
            NodeKind::Loft {
                sections,
                policy: interpolation,
                caps,
            } => {
                if *caps != CapMode::Both {
                    return Err(self.unkept(UnkeptRequest::OpenCaps));
                }
                if *interpolation != Interpolation::Ruled {
                    return Err(self.unkept(UnkeptRequest::SmoothInterpolation));
                }
                let sections = sections.iter().map(|section| {
                    let profile = recipe
                        .profile(section.profile)
                        .expect("a recipe's profiles resolve");
                    (section.placement, profile)
                });
                Loft::from_profiles(sections, outer, &LoftPolicy::new(policy.profile))
                    .map(NativeSource::from)
                    .map_err(|error| NativeLoweringError::Loft { node: id, error })?
            }
            _ => unreachable!("only leaves are built as leaves"),
        };
        // A leaf's caps, under its label, or, for a finished extrusion
        // without one, its outermost finish's, as mesh evaluation labels
        // the surfaces of the extrusion it finishes.
        let label = self.label().or_else(|| {
            let (finish, ..) = finishes.first()?;
            recipe.source_of(*finish).map(Arc::from)
        });
        let mut surfaces: Vec<_> = [(End::Start, Feature::CapStart), (End::End, Feature::CapEnd)]
            .into_iter()
            .filter_map(|(end, feature)| {
                let face = source.cap(end)?;
                let source = label.clone();
                Some((face, SurfaceOrigin { feature, source }))
            })
            .collect();
        surfaces.extend(floors);
        // An extrusion or revolution is placed by its own placement in
        // the node's coordinates; sweeps and lofts stand in them.
        let chain = match kind {
            NodeKind::Extrude { placement, .. } | NodeKind::Revolve { placement, .. } => {
                self.chain.then(*placement)
            }
            _ => self.chain.clone(),
        };
        Ok(Lowered {
            source,
            // The outermost pocket or finish produced the body.
            producer: pockets
                .first()
                .map(|pocket| pocket.0)
                .or_else(|| finishes.first().map(|finish| finish.0))
                .unwrap_or(id),
            surfaces,
            merged: Vec::new(),
            chain,
        })
    }

    /// `child` cut by `plane`, keeping `side`, with the cap tagged `tag`.
    #[inline(never)]
    fn cut(
        self,
        child: Lowered,
        plane: Plane3,
        side: PlaneSide,
        tag: Option<SegTag>,
        policy: &NativeLoweringPolicy,
        operations: &mut Work,
    ) -> Result<Lowered, NativeLoweringError> {
        let refused = |error| NativeLoweringError::PlaneCut {
            node: self.id,
            error,
        };
        // Where the body lies, from the placements that put it there, so
        // that a placement and its rigid inverse leave no trace.
        let frame = child.chain.frame();
        let child_chain = child.chain;
        let halfspace = kept_half(&child_chain, plane, side)
            .map_err(|error| refused(ClipError::Geometry(error)))?;
        let result = intersect_half_space_with_roles(
            &child.source.to_body(),
            &halfspace,
            &policy.clip,
            tag.into_iter().collect(),
            (),
        )
        .map_err(refused)?;
        let report = result.report;
        if report.outcome == ClipOutcome::Empty {
            return Err(NativeLoweringError::Empty { node: self.id });
        }
        let mut surfaces: Vec<_> = carried(child.surfaces, |face| {
            report.faces[face.index()].result.into_iter().collect()
        })
        .collect();
        if let Some(face) = report.cap {
            let (feature, source) = (Feature::PlaneCutCap, self.label());
            surfaces.push((face, SurfaceOrigin { feature, source }));
        }
        let source = NativeSource::from_measured_body(result.body, self.outer * frame, None)
            .map_err(|_| refused(ClipError::Geometry(GeometryError::NonFinite)))?;
        let merged = moved(child.merged, |face| {
            report.faces[face.index()].result.into_iter().collect()
        });
        operations.push(NativeOperation::PlaneCut {
            node: self.id,
            halfspace,
            report,
        });
        Ok(Lowered {
            source,
            producer: self.id,
            surfaces,
            merged,
            chain: self.chain.and(&child_chain),
        })
    }

    /// `base` drilled from `axis`'s entry along its direction in `steps`,
    /// the faces made tagged `tag`, keeping `machining`'s clearances.
    #[inline(never)]
    fn bored(
        self,
        base: Lowered,
        axis: [[f64; 3]; 2],
        steps: &[exedra_constructive::ir::BoreStep],
        tag: Option<SegTag>,
        machining: &MachiningPolicy,
        operations: &mut Work,
    ) -> Result<Lowered, NativeLoweringError> {
        let refused = |error| NativeLoweringError::Bore {
            node: self.id,
            error,
        };
        let frame = base.chain.frame();
        let child_chain = base.chain;
        let steps: Vec<_> = steps
            .iter()
            .map(|step| BoreStep {
                radius: step.radius,
                end: match step.end {
                    BoreEnd::Depth(depth) => BoreDepth::ToDepth(depth),
                    BoreEnd::Through => BoreDepth::Through,
                },
            })
            .collect();
        let [entry, direction] = axis;
        let tool = BoreTool::new(
            child_chain.local(entry, true),
            child_chain.local(direction, false),
            &steps,
        )
        .map_err(refused)?;
        let result = subtract_bore_with_roles(
            &base.source.to_body(),
            &tool,
            machining,
            tag.into_iter().collect(),
            (),
        )
        .map_err(refused)?;
        let report = result.report;
        let label = self.label();
        let mut surfaces: Vec<_> =
            carried(base.surfaces, |face| images(&report.faces, face)).collect();
        let made = report
            .shoulders
            .iter()
            .enumerate()
            .map(|(step, &face)| {
                let step = u16::try_from(step).expect("at most 256 steps");
                (face, Feature::BoreShoulder { step })
            })
            .chain(report.floor.map(|face| (face, Feature::BoreFloor)));
        for (face, feature) in made {
            let source = label.clone();
            surfaces.push((face, SurfaceOrigin { feature, source }));
        }
        let integrals = integrals(&base.source)
            .map(|[v, a]| [v - report.removed_volume, a + report.surface_area_delta]);
        let source = NativeSource::from_measured_body(result.body, self.outer * frame, integrals)
            .map_err(|_| refused(MachiningError::NumericLimit.into()))?;
        let merged = moved(base.merged, |face| images(&report.faces, face));
        operations.push(NativeOperation::Bore {
            node: self.id,
            tool,
            report,
        });
        Ok(Lowered {
            source,
            producer: self.id,
            surfaces,
            merged,
            chain: self.chain.and(&child_chain),
        })
    }

    /// `base` cut through by `passages`, their walls tagged `tag`, keeping
    /// `machining`'s clearances.
    #[inline(never)]
    fn passed(
        self,
        base: Lowered,
        passages: &[exedra_constructive::ir::Passage],
        tag: Option<SegTag>,
        machining: &MachiningPolicy,
        operations: &mut Work,
    ) -> Result<Lowered, NativeLoweringError> {
        let refused = |error| NativeLoweringError::Passages {
            node: self.id,
            error,
        };
        let frame = base.chain.frame();
        let tools = passages
            .iter()
            .map(|passage| {
                CylinderTool::new(
                    base.chain.local(passage.point, true),
                    base.chain.local(passage.direction, false),
                    passage.radius,
                )
                .map_err(|error| refused(MachiningError::Geometry(error).into()))
            })
            .collect::<Result<Vec<_>, _>>()?;
        let body = base.source.to_body();
        let tags: Vec<_> = tag.into_iter().collect();
        // One passage is a through cut, which also leaves through faces
        // oblique to it; several are cut together.
        let (body, faces, delta, operation) = if let [tool] = &tools[..] {
            let result = subtract_through_cylinder_with_roles(&body, tool, machining, tags, ())
                .map_err(|error| refused(error.into()))?;
            let report = result.report;
            (
                result.body,
                report.faces.clone(),
                [report.removed_volume, report.surface_area_delta],
                NativeOperation::Passage {
                    node: self.id,
                    tool: tool.clone(),
                    report,
                },
            )
        } else {
            let result = subtract_parallel_passages_with_roles(&body, &tools, machining, tags, ())
                .map_err(refused)?;
            let report = result.report;
            (
                result.body,
                report.faces.clone(),
                [report.removed_volume, report.surface_area_delta],
                NativeOperation::Passages {
                    node: self.id,
                    tools,
                    report,
                },
            )
        };
        let surfaces = carried(base.surfaces, |face| images(&faces, face)).collect();
        let integrals = integrals(&base.source).map(|[v, a]| [v - delta[0], a + delta[1]]);
        let source = NativeSource::from_measured_body(body, self.outer * frame, integrals)
            .map_err(|_| refused(PassageError::from(MachiningError::NumericLimit)))?;
        operations.push(operation);
        Ok(Lowered {
            source,
            producer: self.id,
            surfaces,
            merged: moved(base.merged, |face| images(&faces, face)),
            chain: self.chain.and(&base.chain),
        })
    }

    /// `operands` lowered and combined by `op`, one level deeper than
    /// `depth`.
    #[inline(never)]
    fn combined(
        self,
        op: CsgOp,
        operands: &[NodeId],
        policy: &NativeLoweringPolicy,
        depth: u32,
        operations: &mut Work,
    ) -> Result<Lowered, NativeLoweringError> {
        let refused = |operand, error| NativeLoweringError::Boolean {
            node: self.id,
            operand,
            error,
        };
        let lowered = |operand, operations: &mut Work| {
            lower(self.recipe, operand, policy, depth + 1, operations)
        };
        let mut combined = Combined::from(lowered(operands[0], operations)?);
        for (index, &operand) in operands.iter().enumerate().skip(1) {
            let other = lowered(operand, operations)?;
            let operation;
            (combined, operation) = combined
                .with(op, other, policy)
                .map_err(|error| refused(index, error))?;
            operations.push(operation.at(self.id, index));
        }
        let source = NativeSource::from_measured_body(
            combined.body,
            self.outer * combined.chain.frame(),
            combined.integrals,
        )
        .map_err(|_| refused(0, NativeBooleanError::Geometry(GeometryError::NonFinite)))?;
        Ok(Lowered {
            source,
            producer: self.id,
            surfaces: combined.surfaces,
            merged: combined.merged,
            chain: self.chain.and(&combined.chain),
        })
    }
}

/// The material `side` of `plane` keeps, both in the coordinates a body's
/// `chain` starts from, as a half-space in the body's own.
fn kept_half(chain: &Chain, plane: Plane3, side: PlaneSide) -> Result<HalfSpace, GeometryError> {
    // Moved into the body as authored, and only then made unit: dividing
    // a distance of the size of where the body lies by the normal's length
    // would round it by that much.
    let (normal, distance) = chain.plane(plane.normal, plane.distance);
    let (local, offset) = Plane3 { normal, distance }
        .normalized()
        .ok_or(GeometryError::ZeroDirection)?;
    let outward = match side {
        PlaneSide::Negative => local,
        PlaneSide::Positive => scale(local, -1.0),
    };
    HalfSpace::new(scale(local, offset), outward)
}

/// The frame `attachment` resolves to on its native support: on the
/// selected faces' plane, where the authored line meets it, with +Z their
/// outward normal and X the authored direction projected into the plane,
/// as mesh evaluation resolves it. The selected faces must form one
/// connected patch on one plane, within the policy's distance tolerance,
/// and none may merge the selected surface with others, whose boundary
/// it would not keep: `node` refuses that as unkept.
fn attach(
    recipe: &Recipe,
    node: NodeId,
    support: &Lowered,
    attachment: &WorkplaneAttachment,
    policy: &WorkplanePolicy,
) -> Result<(Placement3, Placement3), NativeLoweringError> {
    let faces = selected(recipe, support, attachment, policy)
        .map_err(|error| NativeLoweringError::Attachment { node, error })?;
    if faces.iter().any(|face| support.merged.contains(face)) {
        return Err(NativeLoweringError::Unkept {
            node,
            request: UnkeptRequest::MergedSurface,
        });
    }
    frame_on(support, &faces, attachment, policy)
        .map_err(|error| NativeLoweringError::Attachment { node, error })
}

/// The faces, sorted, that `attachment` selects on `support`, connected.
fn selected(
    recipe: &Recipe,
    support: &Lowered,
    attachment: &WorkplaneAttachment,
    policy: &WorkplanePolicy,
) -> Result<Vec<FaceId>, WorkplaneError> {
    if !policy.is_valid() {
        return Err(WorkplaneError::InvalidInput);
    }
    let (feature, label) = match &attachment.surface {
        SurfaceSelector::StartCap => (Feature::CapStart, None),
        SurfaceSelector::EndCap => (Feature::CapEnd, None),
        SurfaceSelector::SourceStartCap(label) => (Feature::CapStart, Some(label.as_str())),
        SurfaceSelector::SourceEndCap(label) => (Feature::CapEnd, Some(label.as_str())),
        SurfaceSelector::SourceFloor(label) => (Feature::PocketFloor, Some(label.as_str())),
        SurfaceSelector::Region(_) | SurfaceSelector::OperandRegion(_) => {
            return Err(WorkplaneError::EmptySelection);
        }
    };
    if label.is_some_and(|label| recipe.source_is_ambiguous(label)) {
        return Err(WorkplaneError::AmbiguousSelection);
    }
    let mut faces: Vec<FaceId> = support
        .surfaces
        .iter()
        .filter(|(_, origin)| {
            origin.feature == feature
                && label.is_none_or(|label| origin.source.as_deref() == Some(label))
        })
        .map(|&(face, _)| face)
        .collect();
    faces.sort_unstable_by_key(|face| face.0);
    faces.dedup();
    if faces.len() > policy.max_faces as usize {
        return Err(WorkplaneError::BudgetExceeded);
    }
    if faces.is_empty() {
        return Err(WorkplaneError::EmptySelection);
    }
    if faces.len() > 1 && !connected(&support.source.to_body(), &faces) {
        return Err(WorkplaneError::AmbiguousSelection);
    }
    Ok(faces)
}

/// The frame of `attachment` on the plane of `faces`, selected on
/// `support`: on the first face's own frame. With it, the same frame in
/// the support's body's coordinates, composed there exactly.
///
/// The faces are judged one plane in the support's own coordinates, so
/// that where the support lies cannot decide it. The attachment is
/// resolved against the first face's frame as the support reports it,
/// [`NativeSource::planar_frame`], so that an attachment on that frame's
/// origin along its X turns nothing, wherever the support lies.
fn frame_on(
    support: &Lowered,
    faces: &[FaceId],
    attachment: &WorkplaneAttachment,
    policy: &WorkplanePolicy,
) -> Result<(Placement3, Placement3), WorkplaneError> {
    let (&first, rest) = faces.split_first().ok_or(WorkplaneError::EmptySelection)?;
    let plane = |face| {
        support
            .source
            .geometry()
            .body_planar_frame(face)
            .map_err(|_| WorkplaneError::NonPlanar)
    };
    let column = |frame: Placement3, k: usize| frame.rows.map(|row| row[k]);
    let local = plane(first)?;
    let (normal, point) = (column(local, 2), column(local, 3));
    for &face in rest {
        let other = plane(face)?;
        if norm(sub(column(other, 2), normal)) > policy.distance_tolerance
            || dot(normal, sub(column(other, 3), point)).abs() > policy.distance_tolerance
        {
            return Err(WorkplaneError::NonPlanar);
        }
    }
    let frame = support
        .source
        .planar_frame(first)
        .map_err(|_| WorkplaneError::NonPlanar)?;
    let turn = on_plane(frame, attachment, policy)?;
    Ok((frame * turn, local * turn))
}

/// The frame `attachment` resolves to on the plane `face` frames, whose +Z
/// is its outward normal, in the face's own coordinates: moved within its
/// plane to where the authored line meets it and turned about its normal
/// to the authored X.
///
/// It is resolved in the face's own coordinates rather than rebuilt from
/// the normal, so that an attachment at the face's origin along its X is
/// the identity, and a solid on it keeps its support's orientation and
/// cap plane exactly, as an exact Boolean of the two requires. An authored X within the analytic frame tolerance of one of
/// the face's axes is that axis.
fn on_plane(
    face: Placement3,
    attachment: &WorkplaneAttachment,
    policy: &WorkplanePolicy,
) -> Result<Placement3, WorkplaneError> {
    let projection =
        normalize(local(face, attachment.projection, 0.0)).ok_or(WorkplaneError::InvalidInput)?;
    let x =
        normalize(local(face, attachment.x_direction, 0.0)).ok_or(WorkplaneError::InvalidInput)?;
    let anchor = local(face, attachment.anchor, 1.0);
    let across = projection[2];
    if across.abs() < policy.min_projection_cos {
        return Err(WorkplaneError::ParallelProjection);
    }
    let reach = anchor[2] / across;
    let origin = [
        anchor[0] - projection[0] * reach,
        anchor[1] - projection[1] * reach,
        0.0,
    ];
    let sine = norm([x[0], x[1], 0.0]);
    if sine < policy.min_axis_sine {
        return Err(WorkplaneError::ParallelAxis);
    }
    let off_axis = |v: f64| v.abs() <= FRAME_TOLERANCE * sine;
    let [cos, sin] = match (off_axis(x[0]), off_axis(x[1])) {
        (_, true) => [x[0].signum(), 0.0],
        (true, false) => [0.0, x[1].signum()],
        (false, false) => [x[0] / sine, x[1] / sine],
    };
    Ok(Placement3::from_axes(
        [cos, sin, 0.0],
        [-sin, cos, 0.0],
        [0.0, 0.0, 1.0],
        origin,
    ))
}

/// `p` in the coordinates of the frame `frame`, as a point where `w` is 1
/// and a direction where it is 0.
fn local(frame: Placement3, p: [f64; 3], w: f64) -> [f64; 3] {
    let d: [f64; 3] = core::array::from_fn(|i| p[i] - w * frame.rows[i][3]);
    core::array::from_fn(|i| (0..3).map(|j| frame.rows[j][i] * d[j]).sum())
}

/// Whether `faces`, sorted, form one patch of `body` connected through
/// the edges they share.
fn connected(body: &Body<Vec<SegTag>>, faces: &[FaceId]) -> bool {
    let edges = |face: FaceId| {
        body.faces()[face.index()]
            .loops
            .iter()
            .flat_map(|id| body.loops()[id.index()].coedges.iter().map(|c| c.edge))
    };
    let mut by_edge = BTreeMap::<_, Vec<usize>>::new();
    for (index, &face) in faces.iter().enumerate() {
        for edge in edges(face) {
            by_edge.entry(edge.0).or_default().push(index);
        }
    }
    let mut reached = alloc::vec![false; faces.len()];
    let mut stack = alloc::vec![0];
    reached[0] = true;
    while let Some(index) = stack.pop() {
        for edge in edges(faces[index]) {
            for &next in &by_edge[&edge.0] {
                if !core::mem::replace(&mut reached[next], true) {
                    stack.push(next);
                }
            }
        }
    }
    reached.into_iter().all(|reached| reached)
}

/// Operands combined so far: a body in its own frame, its exact volume
/// and area where every step carried them, and the origins of its faces
/// a selector can name.
struct Combined {
    body: Body<Vec<SegTag>>,
    frame: Placement3,
    integrals: Option<[f64; 2]>,
    surfaces: Vec<(FaceId, SurfaceOrigin)>,
    merged: Vec<FaceId>,
    /// Where the coordinates of the first operand, whose frame these keep,
    /// lie.
    chain: Chain,
}

/// What combining one more operand did, before it is attributed to its
/// node.
enum Step {
    Arrangement(RectilinearReport),
    ThroughCut(CylinderTool, MachiningReport),
}

impl Step {
    fn at(self, node: NodeId, operand: usize) -> NativeOperation {
        match self {
            Self::Arrangement(report) => NativeOperation::Arrangement {
                node,
                operand,
                report,
            },
            Self::ThroughCut(tool, report) => NativeOperation::ThroughCut {
                node,
                operand,
                tool,
                report,
            },
        }
    }
}

/// The faces `faces` become, given each one's images.
fn moved(faces: Vec<FaceId>, images: impl Fn(FaceId) -> Vec<FaceId>) -> Vec<FaceId> {
    faces.into_iter().flat_map(images).collect()
}

/// The source's exact volume and area, where it has both.
fn integrals(source: &NativeSource) -> Option<[f64; 2]> {
    source
        .volume()
        .ok()
        .zip(source.surface_area().ok())
        .map(Into::into)
}

/// The faces a machining cut left of `face`.
fn images(changes: &[FaceChange], face: FaceId) -> Vec<FaceId> {
    changes
        .iter()
        .filter(|change| change.source == face)
        .map(|change| change.result)
        .collect()
}

/// The origins `surfaces` pass to their faces' images.
fn carried(
    surfaces: Vec<(FaceId, SurfaceOrigin)>,
    images: impl Fn(FaceId) -> Vec<FaceId>,
) -> impl Iterator<Item = (FaceId, SurfaceOrigin)> {
    surfaces.into_iter().flat_map(move |(face, origin)| {
        images(face)
            .into_iter()
            .map(move |image| (image, origin.clone()))
    })
}

impl Combined {
    fn from(lowered: Lowered) -> Self {
        let source = lowered.source;
        Self {
            body: source.to_body(),
            frame: source.frame(),
            integrals: integrals(&source),
            surfaces: lowered.surfaces,
            merged: lowered.merged,
            chain: lowered.chain,
        }
    }

    /// These operands combined with `other` by `op`: cut through by it
    /// where a difference's cutter is a circular extrusion passing
    /// through, otherwise arranged exactly with it.
    fn with(
        self,
        op: CsgOp,
        other: Lowered,
        policy: &NativeLoweringPolicy,
    ) -> Result<(Self, Step), NativeBooleanError> {
        if op == CsgOp::Difference
            && let Some((tool, tags)) = self.through_cylinder(&other)?
        {
            let result = subtract_through_cylinder_with_roles(
                &self.body,
                &tool,
                &policy.machining,
                tags,
                (),
            )
            .map_err(NativeBooleanError::Machining)?;
            let report = result.report;
            let integrals = self.integrals.map(|[volume, area]| {
                [
                    volume - report.removed_volume,
                    area + report.surface_area_delta,
                ]
            });
            // The cutter leaves only its wall, which carries its tags.
            let images = |face| images(&report.faces, face);
            let surfaces = carried(self.surfaces, images).collect();
            let combined = Self {
                body: result.body,
                frame: self.frame,
                integrals,
                surfaces,
                merged: moved(self.merged, images),
                chain: self.chain,
            };
            return Ok((combined, Step::ThroughCut(tool, report)));
        }
        let right = into_frame(
            other.source.to_body(),
            self.relative(&other),
            policy.boolean.geometry_gap,
        )?;
        let operation = match op {
            CsgOp::Union => BooleanOperation::Union,
            CsgOp::Intersection => BooleanOperation::Intersection,
            CsgOp::Difference => BooleanOperation::Difference,
        };
        let result = boolean_rectilinear(&self.body, &right, operation, &policy.boolean)
            .map_err(NativeBooleanError::Rectilinear)?;
        let report = result.report;
        if report.material_cells == 0 {
            return Err(NativeBooleanError::Empty);
        }
        let mut sources = report.face_sources.iter();
        let body = result.body.map_roles(
            |()| {
                let mut tags = BTreeSet::new();
                for source in sources.next().expect("one correspondence per output face") {
                    let body = match source.operand {
                        Operand::Left => &self.body,
                        Operand::Right => &right,
                    };
                    tags.extend(body.faces()[source.face.index()].role.iter().copied());
                }
                tags.into_iter().collect()
            },
            |()| (),
        );
        // An output face that merges input faces of different origins, or
        // already merged ones, stands for none of them alone.
        let origins = |operand: Operand, face: FaceId| {
            let surfaces = match operand {
                Operand::Left => &self.surfaces,
                Operand::Right => &other.surfaces,
            };
            let mut origins: Vec<_> = surfaces
                .iter()
                .filter(|(at, _)| *at == face)
                .map(|(_, origin)| origin)
                .collect();
            origins.sort_unstable();
            origins
        };
        let was_merged = |operand: Operand, face: FaceId| match operand {
            Operand::Left => self.merged.contains(&face),
            Operand::Right => other.merged.contains(&face),
        };
        let merged = report
            .face_sources
            .iter()
            .enumerate()
            .filter(|(_, sources)| {
                let first = sources.first().map(|s| origins(s.operand, s.face));
                sources.iter().any(|s| {
                    was_merged(s.operand, s.face) || Some(origins(s.operand, s.face)) != first
                })
            })
            .map(|(face, _)| FaceId(u32::try_from(face).expect("native face ids fit u32")))
            .collect();
        let images = |faces: &[Vec<FaceId>], face: FaceId| faces[face.index()].clone();
        let mut surfaces: Vec<_> = carried(self.surfaces, |face| images(&report.left_faces, face))
            .chain(carried(other.surfaces, |face| {
                images(&report.right_faces, face)
            }))
            .collect();
        // An operand shared with those before it brings origins they
        // already carry: each is kept once, or they would double with
        // every union of a node with itself.
        surfaces.sort_unstable();
        surfaces.dedup();
        let combined = Self {
            body,
            frame: self.frame,
            integrals: Some([report.volume, report.surface_area]),
            surfaces,
            merged,
            chain: self.chain,
        };
        Ok((combined, Step::Arrangement(report)))
    }

    /// The placement taking `other`'s body into these operands'
    /// coordinates, from where each was placed, exactly: a boss authored on
    /// its support's cap stands exactly on it, however far from the origin.
    /// Turns are compared as authored: one that is not exactly a signed
    /// permutation of the other, however near, is no such permutation,
    /// and the arrangement refuses it.
    fn relative(&self, other: &Lowered) -> Placement3 {
        self.chain.relative(&other.chain)
    }

    /// The cylinder `cutter` sweeps, in these operands' coordinates, and its
    /// wall's tags, when it is an extrusion of arcs of exactly one circle,
    /// without holes or pockets, whose ends lie beyond these operands'
    /// conservative bounds,
    /// so that it cuts all the way through them as the infinite cylinder
    /// does.
    fn through_cylinder(
        &self,
        cutter: &Lowered,
    ) -> Result<Option<(CylinderTool, Vec<SegTag>)>, NativeBooleanError> {
        let Some(extrusion) = cutter.source.as_extrusion() else {
            return Ok(None);
        };
        let profile = extrusion.profile();
        if !profile.holes().is_empty() || !extrusion.pockets().is_empty() {
            return Ok(None);
        }
        let outline = profile.outer();
        let Some(first) = outline.arc(0) else {
            return Ok(None);
        };
        // One circle exactly: every arc resolves to the support its native
        // wall would have. Any arc on another, however near, is not this
        // cylinder.
        let circular = (0..outline.segments().len()).all(|k| {
            outline
                .arc(k)
                .is_some_and(|arc| arc.center == first.center && arc.radius == first.radius)
        });
        if !circular {
            return Ok(None);
        }
        // The axis, from the cutter's body into these operands', exactly.
        let center = [first.center[0], first.center[1], 0.0];
        let point = self.chain.map(&cutter.chain, center, true);
        let direction = self.chain.map(&cutter.chain, [0.0, 0.0, 1.0], false);
        let [lo, hi] = self
            .body
            .conservative_bounds_in(Placement3::IDENTITY)
            .map_err(|_| NativeBooleanError::Geometry(GeometryError::NonFinite))?;
        let through = (0..8).all(|corner| {
            let p = core::array::from_fn(|i| if corner >> i & 1 == 0 { lo[i] } else { hi[i] });
            let along = dot(sub(p, point), direction);
            0.0 < along && along < extrusion.length()
        });
        if !through {
            return Ok(None);
        }
        let tool = CylinderTool::new(point, direction, first.radius)
            .map_err(NativeBooleanError::Geometry)?;
        let tags = outline
            .segments()
            .iter()
            .filter_map(|segment| segment.tag)
            .collect::<BTreeSet<_>>()
            .into_iter()
            .collect();
        Ok(Some((tool, tags)))
    }
}

/// Where `axes` take each axis: the axis it becomes and its sign, where
/// every column is an axis exactly, or one reversed.
fn signed_permutation(axes: Placement3) -> Option<[(usize, f64); 3]> {
    let column = |k: usize| axes.rows.map(|row| row[k]);
    let mut turned = [(0, 1.0); 3];
    for (k, axis) in turned.iter_mut().enumerate() {
        let c = column(k);
        let j = (0..3).find(|&j| c[j] != 0.0)?;
        if c[j].abs() != 1.0 || (0..3).any(|i| i != j && c[i] != 0.0) {
            return None;
        }
        *axis = (j, c[j]);
    }
    let distinct =
        turned[0].0 != turned[1].0 && turned[0].0 != turned[2].0 && turned[1].0 != turned[2].0;
    distinct.then_some(turned)
}

/// `body` moved into other coordinates by `relative`, whose axes must be
/// a signed permutation: its points, lines and planes turned exactly and
/// translated, which is exact for the axis-aligned bodies an exact
/// arrangement takes but for the translation's own rounding, and
/// revalidated to `gap`. Nothing is snapped: planes the translation
/// leaves apart stay apart, for the arrangement to refuse if they are too
/// close.
fn into_frame(
    body: Body<Vec<SegTag>>,
    relative: Placement3,
    gap: f64,
) -> Result<Body<Vec<SegTag>>, NativeBooleanError> {
    if relative == Placement3::IDENTITY {
        return Ok(body);
    }
    let axes = signed_permutation(relative).ok_or(NativeBooleanError::Orientation)?;
    // A vector in the body's coordinates in the others': its components
    // moved and signed, exactly.
    let turn = |v: [f64; 3]| {
        let mut turned = [0.0; 3];
        for (k, &(j, sign)) in axes.iter().enumerate() {
            turned[j] = v[k] * sign;
        }
        turned
    };
    let offset = relative.rows.map(|row| row[3]);
    let place = |p: [f64; 3]| add(turn(p), offset);
    let column = |frame: Placement3, k: usize| frame.rows.map(|row| row[k]);
    let mut parts = body.into_parts();
    for point in &mut parts.vertices {
        *point = place(*point);
    }
    for edge in &mut parts.edges {
        if let EdgeGeometry::Curve {
            curve: Curve::Line(line),
            range,
        } = &edge.geometry
        {
            let range = *range;
            edge.geometry = EdgeGeometry::Curve {
                curve: Curve::line(place(line.origin()), turn(line.direction()))
                    .map_err(NativeBooleanError::Geometry)?,
                range,
            };
        }
    }
    for (id, face) in parts.faces.iter_mut().enumerate() {
        let unsupported = |reason| {
            NativeBooleanError::Rectilinear(RectilinearError::UnsupportedFace {
                operand: Operand::Right,
                face: FaceId(u32::try_from(id).expect("native face ids fit u32")),
                reason,
            })
        };
        if !matches!(face.surface, Surface::Plane(_)) {
            return Err(unsupported(FaceRefusal::NonPlanar));
        }
        for id in &face.loops {
            for co in &parts.loops[id.index()].coedges {
                if !matches!(
                    parts.edges[co.edge.index()].regular(),
                    Some((Curve::Line(_), _))
                ) {
                    return Err(unsupported(FaceRefusal::NonLinearEdge { edge: co.edge }));
                }
            }
        }
        let frame = face.surface.frame();
        let [u, v, normal] = [0, 1, 2].map(|k| turn(column(frame, k)));
        face.surface = Surface::plane(Placement3::from_axes(u, v, normal, place(column(frame, 3))))
            .map_err(NativeBooleanError::Geometry)?;
    }
    Body::try_from_parts(parts, &ValidationPolicy { max_gap: gap })
        .map_err(NativeBooleanError::Moved)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{CompilePolicy, PartCompiler, PartInput, PartSource};
    use exedra_constructive::{
        builders,
        ir::{CsgOp, Node, RecipeBuilder},
        profile::{Loop2, Profile2, Seg2, SegKind},
    };
    use exedra_curves::profile::SegTag;
    use exedra_math::{add, cross, scale};

    const POLICY: ProfilePolicy = ProfilePolicy::new(1e-9);

    fn lowering() -> NativeLoweringPolicy {
        NativeLoweringPolicy::new(POLICY)
    }

    fn plate() -> Profile2 {
        builders::rect_centered(40.0, 30.0)
            .unwrap()
            .with_cutouts([builders::circle(3.0).unwrap().tagged(SegTag(7))])
            .unwrap()
    }

    fn extrude(profile: ProfileId) -> NodeKind {
        NodeKind::Extrude {
            profile,
            placement: Placement3::translate(1.0, 2.0, 3.0),
            height: 12.0,
            caps: CapMode::Both,
        }
    }

    #[test]
    fn extrusions_lower_to_the_solid_built_directly() {
        let mut builder = RecipeBuilder::new();
        let profile = builder.add_profile(plate());
        let kind = extrude(profile);
        let leaf = builder.add_node(kind).unwrap();
        let root = builder
            .add_node(NodeKind::Transform {
                child: leaf,
                xf: Placement3::translate(10.0, 0.0, 0.0),
            })
            .unwrap();
        let recipe = builder.finish(root).unwrap();
        let lowered = NativeSource::from_recipe(&recipe, &lowering()).unwrap();
        let direct = NativeSource::from(
            Extrusion::new(
                plate().to_profile(&POLICY).unwrap(),
                Placement3::translate(11.0, 2.0, 3.0),
                12.0,
            )
            .unwrap(),
        );
        assert_eq!(lowered.fingerprint(), direct.fingerprint());
        let exact = (1200.0 - core::f64::consts::PI * 9.0) * 12.0;
        assert!((lowered.volume().unwrap() - exact).abs() < 1e-9);
        let solid = lowered.as_extrusion().unwrap();
        assert_eq!(
            solid.faces_tagged(SegTag(7)).count(),
            2,
            "the bore's two arcs"
        );

        // Mesh evaluation of the same recipe encloses the same volume, to
        // its chords.
        let source = PartSource::Recipe(recipe);
        let parts = PartCompiler::new()
            .compile_parts(
                &[PartInput::new("plate", &source)],
                &CompilePolicy::default(),
            )
            .unwrap();
        let meshed = parts.part(crate::PartId(0)).unwrap().bodies[0]
            .signed_volume()
            .unwrap()
            .value;
        assert!((meshed - exact).abs() < 1e-3 * exact, "{meshed} {exact}");
    }

    #[test]
    fn lowered_bodies_keep_their_producing_label() {
        let mut builder = RecipeBuilder::new();
        let profile = builder.add_profile(plate());
        let label = builder.source_ref("plate");
        let leaf = builder
            .add_node(Node::new(extrude(profile)).with_source(label))
            .unwrap();
        let root = builder
            .add_node(NodeKind::Transform {
                child: leaf,
                xf: Placement3::translate(1.0, 0.0, 0.0),
            })
            .unwrap();
        let recipe = builder.finish(root).unwrap();
        let native = NativeSource::from_recipe(&recipe, &lowering()).unwrap();
        assert_eq!(native.label(), Some("plate"));
        let unlabelled = NativeSource::from(native.as_extrusion().unwrap().clone());
        assert_ne!(native.fingerprint(), unlabelled.fingerprint());
        for source in [PartSource::Recipe(recipe), PartSource::Native(native)] {
            let snapshot = PartCompiler::new()
                .compile_snapshot(
                    &[PartInput::new("plate", &source)],
                    &CompilePolicy::default(),
                )
                .unwrap();
            assert!(snapshot.body_by_source(crate::PartId(0), "plate").is_ok());
        }
    }

    #[test]
    fn revolutions_lower_with_their_placement() {
        let mut builder = RecipeBuilder::new();
        let ring = builder.add_profile(
            builders::rect_centered(2.0, 4.0)
                .unwrap()
                .translated((5.0, 0.0))
                .unwrap(),
        );
        let root = builder
            .add_node(NodeKind::Revolve {
                profile: ring,
                placement: Placement3::translate(0.0, 0.0, 1.0),
                sweep: core::f64::consts::TAU,
                caps: CapMode::Both,
            })
            .unwrap();
        let lowered =
            NativeSource::from_recipe(&builder.finish(root).unwrap(), &lowering()).unwrap();
        // Pappus: area 8 about a centroid at radius 5.
        let exact = 8.0 * core::f64::consts::TAU * 5.0;
        assert!((lowered.volume().unwrap() - exact).abs() < 1e-9 * exact);
        assert_eq!(lowered.family(), crate::NativeFamily::Revolution);
    }

    /// The recipe compiled by mesh evaluation, and natively: their volumes
    /// and boxes, which agree for one solid to the meshes' chords.
    fn both_ways(recipe: Recipe) -> [(f64, [[f64; 3]; 2]); 2] {
        let native = PartSource::Native(NativeSource::from_recipe(&recipe, &lowering()).unwrap());
        let recipe = PartSource::Recipe(recipe);
        let parts = PartCompiler::new()
            .compile_parts(
                &[
                    PartInput::new("meshed", &recipe),
                    PartInput::new("native", &native),
                ],
                &CompilePolicy::default(),
            )
            .unwrap();
        [0, 1].map(|id| {
            let part = parts.part(crate::PartId(id)).unwrap();
            let volume: f64 = part
                .bodies
                .iter()
                .map(|body| body.signed_volume().unwrap().value)
                .sum();
            let bounds = part.bounds().unwrap();
            (volume, [bounds.min, bounds.max])
        })
    }

    fn agree(both: [(f64, [[f64; 3]; 2]); 2], reach: f64) {
        let [(meshed, a), (native, b)] = both;
        assert!(
            (meshed - native).abs() < 2e-3 * native.abs(),
            "{meshed} {native}"
        );
        for k in 0..2 {
            for axis in 0..3 {
                assert!((a[k][axis] - b[k][axis]).abs() < reach, "{a:?} {b:?}");
            }
        }
    }

    #[test]
    fn pocketed_extrusions_lower_with_every_pocket() {
        let mut builder = RecipeBuilder::new();
        let profile = builder.add_profile(plate());
        let leaf = builder.add_node(extrude(profile)).unwrap();
        let recess = builder.add_profile(
            builders::rect_centered(10.0, 6.0)
                .unwrap()
                .translated((-10.0, 5.0))
                .unwrap()
                .tagged(SegTag(9)),
        );
        let first = builder
            .add_node(NodeKind::Pocket {
                base: leaf,
                profile: recess,
                end: ExtrusionEnd::End,
                depth: 4.0,
                tag: None,
            })
            .unwrap();
        let slot = builder.add_profile(
            builders::rect_centered(8.0, 4.0)
                .unwrap()
                .translated((10.0, -5.0))
                .unwrap(),
        );
        let root = builder
            .add_node(NodeKind::Pocket {
                base: first,
                profile: slot,
                end: ExtrusionEnd::Start,
                depth: 3.0,
                tag: None,
            })
            .unwrap();
        let recipe = builder.finish(root).unwrap();
        let lowered = NativeSource::from_recipe(&recipe, &lowering()).unwrap();
        let solid = lowered.as_extrusion().unwrap();
        assert_eq!(solid.pockets().len(), 2);
        assert_eq!(solid.faces_tagged(SegTag(9)).count(), 4, "the recess walls");
        let exact = (1200.0 - core::f64::consts::PI * 9.0) * 12.0 - 60.0 * 4.0 - 32.0 * 3.0;
        assert!((lowered.volume().unwrap() - exact).abs() < 1e-9 * exact);
        agree(both_ways(recipe), 1e-4);
    }

    /// A peg attached by `surface` to a rotated block named `block`, with
    /// a pocket named `recess` cut into its end cap.
    fn peg(surface: SurfaceSelector, label: &str) -> Recipe {
        let mut builder = RecipeBuilder::new();
        let profile = builder.add_profile(builders::rect_centered(4.0, 3.0).unwrap());
        let block = builder.source_ref("block");
        let base = builder
            .add_node(
                Node::new(NodeKind::Extrude {
                    profile,
                    placement: Placement3::rotate_z_then_translate(0.4, 5.0, -2.0, 1.0),
                    height: 2.0,
                    caps: CapMode::Both,
                })
                .with_source(block),
            )
            .unwrap();
        let recess = builder.add_profile(
            builders::rect_centered(2.0, 1.0)
                .unwrap()
                .translated((-0.5, 0.5))
                .unwrap(),
        );
        let recess_label = builder.source_ref(label);
        let support = builder
            .add_node(
                Node::new(NodeKind::Pocket {
                    base,
                    profile: recess,
                    end: ExtrusionEnd::End,
                    depth: 0.75,
                    tag: None,
                })
                .with_source(recess_label),
            )
            .unwrap();
        let pin = builder.add_profile(builders::circle(0.1).unwrap());
        let child = builder
            .add_node(NodeKind::Extrude {
                profile: pin,
                placement: Placement3::IDENTITY,
                height: 0.3,
                caps: CapMode::Both,
            })
            .unwrap();
        let attached = builder
            .add_node(NodeKind::OnWorkplane {
                support,
                child,
                attachment: WorkplaneAttachment {
                    surface,
                    anchor: [4.6, -1.5, 0.0],
                    projection: [0.1, -0.2, 1.0],
                    x_direction: [1.0, 1.0, 0.3],
                },
            })
            .unwrap();
        let root = builder
            .add_node(NodeKind::Transform {
                child: attached,
                xf: Placement3::translate(0.0, 0.0, 3.0),
            })
            .unwrap();
        builder.finish(root).unwrap()
    }

    #[test]
    fn attachments_resolve_on_native_caps_and_pocket_floors() {
        for surface in [
            SurfaceSelector::EndCap,
            SurfaceSelector::SourceEndCap("block".into()),
            SurfaceSelector::SourceStartCap("block".into()),
            SurfaceSelector::SourceFloor("recess".into()),
        ] {
            agree(both_ways(peg(surface, "recess")), 1e-4);
        }
    }

    #[test]
    fn attachments_find_each_of_several_pocket_floors() {
        // Two recesses into the end cap of a block 3 tall, 2 and 2.5 deep,
        // and a peg on the floor of either; the second renumbers the faces
        // of the first.
        for (label, at, floor) in [("first", -2.5, 1.0), ("second", 2.5, 0.5)] {
            let mut builder = RecipeBuilder::new();
            let profile = builder.add_profile(builders::rect_centered(10.0, 4.0).unwrap());
            let mut support = builder
                .add_node(NodeKind::Extrude {
                    profile,
                    placement: Placement3::IDENTITY,
                    height: 3.0,
                    caps: CapMode::Both,
                })
                .unwrap();
            for (name, x, depth) in [("first", -2.5, 2.0), ("second", 2.5, 2.5)] {
                let recess = builder.add_profile(
                    builders::rect_centered(2.0, 2.0)
                        .unwrap()
                        .translated((x, 0.0))
                        .unwrap(),
                );
                let source = builder.source_ref(name);
                support = builder
                    .add_node(
                        Node::new(NodeKind::Pocket {
                            base: support,
                            profile: recess,
                            end: ExtrusionEnd::End,
                            depth,
                            tag: None,
                        })
                        .with_source(source),
                    )
                    .unwrap();
            }
            let surface = SurfaceSelector::SourceFloor(label.into());
            let root = peg_on(&mut builder, support, surface, [at, 0.0]);
            let both = both_ways(builder.finish(root).unwrap());
            assert!((both[1].1[0][2] - floor).abs() < 1e-12, "{label}: {both:?}");
            agree(both, 1e-6);
        }
    }

    #[test]
    fn attachments_refuse_as_mesh_evaluation_does() {
        let refusal =
            |surface, label| NativeSource::from_recipe(&peg(surface, label), &lowering()).err();
        assert!(matches!(
            refusal(SurfaceSelector::SourceFloor("block".into()), "recess"),
            Some(NativeLoweringError::Attachment {
                error: WorkplaneError::EmptySelection,
                ..
            })
        ));
        assert!(matches!(
            refusal(SurfaceSelector::SourceEndCap("block".into()), "block"),
            Some(NativeLoweringError::Attachment {
                error: WorkplaneError::AmbiguousSelection,
                ..
            })
        ));
        assert!(matches!(
            refusal(SurfaceSelector::Region(1), "recess"),
            Some(NativeLoweringError::Unkept {
                request: UnkeptRequest::RegionSelection,
                ..
            })
        ));
        // A policy mesh evaluation would refuse, refused alike.
        let mut policy = lowering();
        policy.workplane.min_projection_cos = f64::NAN;
        assert!(matches!(
            NativeSource::from_recipe(&peg(SurfaceSelector::EndCap, "recess"), &policy),
            Err(NativeLoweringError::Attachment {
                error: WorkplaneError::InvalidInput,
                ..
            })
        ));
    }

    /// A box of `size` at `at`, tagged.
    fn cuboid(builder: &mut RecipeBuilder, size: [f64; 3], at: [f64; 3], tag: u32) -> NodeId {
        let profile = builder.add_profile(
            builders::rect_centered(size[0], size[1])
                .unwrap()
                .tagged(SegTag(tag)),
        );
        builder
            .add_node(NodeKind::Extrude {
                profile,
                placement: Placement3::translate(at[0], at[1], at[2]),
                height: size[2],
                caps: CapMode::Both,
            })
            .unwrap()
    }

    fn csg(builder: &mut RecipeBuilder, op: CsgOp, operands: Vec<NodeId>) -> NodeId {
        builder.add_node(NodeKind::Csg { op, operands }).unwrap()
    }

    #[test]
    fn attachments_nested_past_the_policy_are_refused() {
        // Each peg stands on the end cap of the one before.
        let mut builder = RecipeBuilder::new();
        let square = builder.add_profile(builders::rect_centered(1.0, 1.0).unwrap());
        let mut root = builder.add_node(extrude(square)).unwrap();
        for _ in 0..100 {
            let child = builder.add_node(extrude(square)).unwrap();
            root = builder
                .add_node(NodeKind::OnWorkplane {
                    support: root,
                    child,
                    attachment: WorkplaneAttachment {
                        surface: SurfaceSelector::EndCap,
                        anchor: [0.0; 3],
                        projection: [0.0, 0.0, 1.0],
                        x_direction: [1.0, 0.0, 0.0],
                    },
                })
                .unwrap();
        }
        let recipe = builder.finish(root).unwrap();
        assert!(matches!(
            NativeSource::from_recipe(&recipe, &lowering()),
            Err(NativeLoweringError::Depth { maximum: 64, .. })
        ));
    }

    /// The turns a support is placed by, about X alone, near the origin
    /// and far from it, where composing frames rounds the stood-on cap
    /// plane by more, and about all three axes.
    fn turns() -> Vec<Placement3> {
        let mut turns: Vec<_> = [1.0, 1e3, 1e4]
            .into_iter()
            .flat_map(|t| {
                [0.0, 0.3, 0.4, 0.7, 1.1, 2.5]
                    .map(|angle| Placement3::rotate_x_then_translate(angle, t, 2.0 * t, 3.0 * t))
            })
            .collect();
        for [x, y, z] in [[0.2, 0.3, 0.4], [-1.3, 0.9, 2.2], [0.0, 0.0, 0.3]] {
            turns.push(
                Placement3::translate(1.0, 2.0, 3.0)
                    * Placement3::rotate_x_then_translate(x, 0.0, 0.0, 0.0)
                    * Placement3::rotate_y_then_translate(y, 0.0, 0.0, 0.0)
                    * Placement3::rotate_z_then_translate(z, 0.0, 0.0, 0.0),
            );
        }
        turns
    }

    /// A 4 x 4 x 2 block placed by `turn`, combined by `op` with a 1 x 1
    /// square extruded `height` from `from` along the normal of the cap
    /// at `end`, attached as `attachment` makes it of the cap's frame.
    fn on_turned_cap(
        turn: Placement3,
        end: End,
        op: CsgOp,
        [from, height]: [f64; 2],
        attachment: impl Fn(Placement3) -> WorkplaneAttachment,
    ) -> Result<NativeSource, NativeLoweringError> {
        let block = |builder: &mut RecipeBuilder| {
            let block = builder.add_profile(builders::rect_centered(4.0, 4.0).unwrap());
            builder
                .add_node(NodeKind::Extrude {
                    profile: block,
                    placement: turn,
                    height: 2.0,
                    caps: CapMode::Both,
                })
                .unwrap()
        };
        let mut builder = RecipeBuilder::new();
        let host = block(&mut builder);
        let alone = NativeSource::from_recipe(&builder.finish(host).unwrap(), &lowering())?;
        let cap = alone.planar_frame(alone.cap(end).unwrap()).unwrap();
        let mut builder = RecipeBuilder::new();
        let host = block(&mut builder);
        let square = builder.add_profile(builders::rect_centered(1.0, 1.0).unwrap());
        let child = builder
            .add_node(NodeKind::Extrude {
                profile: square,
                placement: Placement3::translate(0.0, 0.0, from),
                height,
                caps: CapMode::Both,
            })
            .unwrap();
        let attached = builder
            .add_node(NodeKind::OnWorkplane {
                support: host,
                child,
                attachment: attachment(cap),
            })
            .unwrap();
        // An intersection takes the attached solid first, the support
        // second, so it is moved onto its support the other way.
        let operands = if op == CsgOp::Intersection {
            alloc::vec![attached, host]
        } else {
            alloc::vec![host, attached]
        };
        let root = csg(&mut builder, op, operands);
        NativeSource::from_recipe(&builder.finish(root).unwrap(), &lowering())
    }

    #[test]
    fn solids_on_a_turned_support_combine_with_it_exactly() {
        let column = |frame: Placement3, k: usize| frame.rows.map(|row| row[k]);
        // As an author would place them: on the cap's own frame, or by a
        // point off the cap along a normal and an X worked out apart from
        // it, which round differently.
        let own = |cap: Placement3| WorkplaneAttachment {
            surface: SurfaceSelector::EndCap,
            anchor: column(cap, 3),
            projection: column(cap, 2),
            x_direction: column(cap, 0),
        };
        for turn in turns() {
            let apart = |_| WorkplaneAttachment {
                surface: SurfaceSelector::EndCap,
                anchor: turn.transform_point([0.0; 3]),
                projection: turn.transform_vector([0.0, 0.0, 1.0]),
                x_direction: turn.transform_vector([1.0, 0.0, 0.0]),
            };
            for (attachment, name) in [(&own as &dyn Fn(_) -> _, "own"), (&apart, "apart")] {
                for (op, extent, volume) in [
                    (CsgOp::Union, [0.0, 1.0], 33.0),
                    (CsgOp::Difference, [-0.5, 0.5], 31.5),
                    (CsgOp::Difference, [0.0, 1.0], 32.0),
                    (CsgOp::Intersection, [-0.5, 1.0], 0.5),
                ] {
                    let lowered = on_turned_cap(turn, End::End, op, extent, attachment)
                        .unwrap_or_else(|error| panic!("{turn:?} {name} {op:?}: {error}"));
                    assert!(
                        (lowered.volume().unwrap() - volume).abs() < 1e-9,
                        "{turn:?} {name} {op:?}"
                    );
                }
            }
            // The start cap's frame is turned over.
            let start = |cap| WorkplaneAttachment {
                surface: SurfaceSelector::StartCap,
                ..own(cap)
            };
            let lowered = on_turned_cap(turn, End::Start, CsgOp::Union, [0.0, 1.0], start).unwrap();
            assert!((lowered.volume().unwrap() - 33.0).abs() < 1e-9, "{turn:?}");
        }
    }

    #[test]
    fn solids_off_their_support_are_not_snapped_onto_it() {
        let column = |frame: Placement3, k: usize| frame.rows.map(|row| row[k]);
        let own = |cap: Placement3| WorkplaneAttachment {
            surface: SurfaceSelector::EndCap,
            anchor: column(cap, 3),
            projection: column(cap, 2),
            x_direction: column(cap, 0),
        };
        for turn in turns() {
            // Lifted off the cap by less than the arrangement's spacing,
            // or even its gap: two planes, too close to arrange, and never
            // taken for one.
            for lift in [1e-7, 5e-10] {
                assert!(matches!(
                    on_turned_cap(turn, End::End, CsgOp::Union, [lift, 1.0], own),
                    Err(NativeLoweringError::Boolean {
                        operand: 1,
                        error: NativeBooleanError::Rectilinear(
                            RectilinearError::PlaneSpacing { .. }
                        ),
                        ..
                    })
                ));
            }
            // Turned about the cap's normal, it is oriented differently.
            let turned = |cap: Placement3| WorkplaneAttachment {
                x_direction: add(column(cap, 0), scale(column(cap, 1), 1e-6)),
                ..own(cap)
            };
            assert!(matches!(
                on_turned_cap(turn, End::End, CsgOp::Union, [0.0, 1.0], turned),
                Err(NativeLoweringError::Boolean {
                    error: NativeBooleanError::Orientation,
                    ..
                })
            ));
        }
    }

    #[test]
    fn solids_on_one_support_combine_in_any_order() {
        let column = |frame: Placement3, k: usize| frame.rows.map(|row| row[k]);
        for turn in turns() {
            let block = |builder: &mut RecipeBuilder| {
                let block = builder.add_profile(builders::rect_centered(4.0, 4.0).unwrap());
                builder
                    .add_node(NodeKind::Extrude {
                        profile: block,
                        placement: turn,
                        height: 2.0,
                        caps: CapMode::Both,
                    })
                    .unwrap()
            };
            let mut builder = RecipeBuilder::new();
            let host = block(&mut builder);
            let alone =
                NativeSource::from_recipe(&builder.finish(host).unwrap(), &lowering()).unwrap();
            let cap = alone.planar_frame(alone.cap(End::End).unwrap()).unwrap();
            // Two squares on the cap, each on the cap's own frame, apart.
            let recipe = |order: usize| {
                let mut builder = RecipeBuilder::new();
                let host = block(&mut builder);
                let square = builder.add_profile(builders::rect_centered(1.0, 1.0).unwrap());
                let [a, b] = [-1.0, 1.0].map(|x| {
                    let child = builder
                        .add_node(NodeKind::Extrude {
                            profile: square,
                            placement: Placement3::translate(x, 0.0, 0.0),
                            height: 1.0,
                            caps: CapMode::Both,
                        })
                        .unwrap();
                    builder
                        .add_node(NodeKind::OnWorkplane {
                            support: host,
                            child,
                            attachment: WorkplaneAttachment {
                                surface: SurfaceSelector::EndCap,
                                anchor: column(cap, 3),
                                projection: column(cap, 2),
                                x_direction: column(cap, 0),
                            },
                        })
                        .unwrap()
                });
                let union =
                    |builder: &mut RecipeBuilder, operands| csg(builder, CsgOp::Union, operands);
                let root = match order {
                    0 => union(&mut builder, alloc::vec![host, a, b]),
                    1 => union(&mut builder, alloc::vec![a, host, b]),
                    2 => union(&mut builder, alloc::vec![a, b, host]),
                    3 => {
                        let pair = union(&mut builder, alloc::vec![a, b]);
                        union(&mut builder, alloc::vec![host, pair])
                    }
                    4 => {
                        let pair = union(&mut builder, alloc::vec![a, b]);
                        union(&mut builder, alloc::vec![pair, host])
                    }
                    _ => {
                        let pair = union(&mut builder, alloc::vec![host, b]);
                        union(&mut builder, alloc::vec![a, pair])
                    }
                };
                builder.finish(root).unwrap()
            };
            for order in 0..6 {
                let lowered = NativeSource::from_recipe(&recipe(order), &lowering())
                    .unwrap_or_else(|error| panic!("{turn:?} order {order}: {error}"));
                assert!(
                    (lowered.volume().unwrap() - 34.0).abs() < 1e-9,
                    "{turn:?} order {order}"
                );
            }
        }
    }

    /// A unit block at `2^53`, where its end cap's plane, composed into
    /// world coordinates, rounds onto its start cap's, and what `stand`
    /// makes of a unit block at the origin, attached on that cap's own
    /// frame: the host and the attached node.
    fn on_far_cap(
        stand: impl FnOnce(&mut RecipeBuilder, NodeId) -> NodeId,
    ) -> (RecipeBuilder, NodeId, NodeId) {
        let far = 2.0_f64.powi(53);
        let mut builder = RecipeBuilder::new();
        let host = cuboid(&mut builder, [1.0; 3], [0.0, 0.0, far], 3);
        let unit = cuboid(&mut builder, [1.0; 3], [0.0; 3], 4);
        let child = stand(&mut builder, unit);
        let attached = builder
            .add_node(NodeKind::OnWorkplane {
                support: host,
                child,
                attachment: WorkplaneAttachment {
                    surface: SurfaceSelector::EndCap,
                    anchor: [0.0, 0.0, far],
                    projection: [0.0, 0.0, 1.0],
                    x_direction: [1.0, 0.0, 0.0],
                },
            })
            .unwrap();
        (builder, host, attached)
    }

    /// What a test stands on a support, made of the block it is given.
    type Stand<'a> = &'a dyn Fn(&mut RecipeBuilder, NodeId) -> NodeId;

    /// The lower half of a unit block at the origin.
    fn halved(builder: &mut RecipeBuilder, child: NodeId) -> NodeId {
        builder
            .add_node(NodeKind::PlaneCut {
                child,
                plane: Plane3 {
                    normal: [0.0, 0.0, 1.0],
                    distance: 0.5,
                },
                side: PlaneSide::Negative,
                cap: exedra_constructive::section::CutCap {
                    region: 0,
                    material: None,
                    tag: None,
                },
            })
            .unwrap()
    }

    #[test]
    fn composites_on_a_support_stay_exactly_on_it() {
        let doubled =
            |builder: &mut RecipeBuilder, unit| csg(builder, CsgOp::Union, alloc::vec![unit, unit]);
        let halved_union = |builder: &mut RecipeBuilder, unit| {
            let union = doubled(builder, unit);
            halved(builder, union)
        };
        // What stands on the cap, and its volume united with the host: one
        // unit block over the host, or half of one, never overlaying it.
        let stands: [(&str, Stand<'_>, f64); 4] = [
            ("block", &|_, unit| unit, 2.0),
            ("union", &doubled, 2.0),
            ("cut", &halved, 1.5),
            ("cut union", &halved_union, 1.5),
        ];
        for (name, stand, volume) in stands {
            for first in [false, true] {
                let (mut builder, host, attached) = on_far_cap(stand);
                let operands = if first {
                    alloc::vec![attached, host]
                } else {
                    alloc::vec![host, attached]
                };
                let root = csg(&mut builder, CsgOp::Union, operands);
                let lowered =
                    NativeSource::from_recipe(&builder.finish(root).unwrap(), &lowering())
                        .unwrap_or_else(|error| panic!("{name}: {error}"));
                assert!(
                    (lowered.volume().unwrap() - volume).abs() < 1e-12,
                    "{name}: {}",
                    lowered.volume().unwrap()
                );
            }
        }
    }

    #[test]
    fn solids_on_one_support_are_told_apart_by_placement() {
        // The attached block's frame, composed out to 2^53, rounds onto
        // the host's, but it is not the host: its union with itself is one
        // block, and with the host two.
        // Operands of a host and the node attached to it.
        type Operands = fn(NodeId, NodeId) -> Vec<NodeId>;
        let cases: [(&str, Operands, f64); 4] = [
            ("itself", |_, attached| alloc::vec![attached, attached], 1.0),
            (
                "host first",
                |host, attached| alloc::vec![host, attached, attached],
                2.0,
            ),
            (
                "host between",
                |host, attached| alloc::vec![attached, host, attached],
                2.0,
            ),
            (
                "host last",
                |host, attached| alloc::vec![attached, attached, host],
                2.0,
            ),
        ];
        for (name, operands, volume) in cases {
            let (mut builder, host, attached) = on_far_cap(|_, unit| unit);
            let root = csg(&mut builder, CsgOp::Union, operands(host, attached));
            let lowered = NativeSource::from_recipe(&builder.finish(root).unwrap(), &lowering())
                .unwrap_or_else(|error| panic!("{name}: {error}"));
            assert!(
                (lowered.volume().unwrap() - volume).abs() < 1e-12,
                "{name}: {}",
                lowered.volume().unwrap()
            );
        }
        // A block on the attached one's end cap stands on it, not on the
        // host whose frame both round onto.
        for stacked_first in [false, true] {
            let (mut builder, _, attached) = on_far_cap(|_, unit| unit);
            let unit = cuboid(&mut builder, [1.0; 3], [0.0; 3], 5);
            let stacked = builder
                .add_node(NodeKind::OnWorkplane {
                    support: attached,
                    child: unit,
                    attachment: WorkplaneAttachment {
                        surface: SurfaceSelector::EndCap,
                        anchor: [0.0, 0.0, 2.0_f64.powi(53)],
                        projection: [0.0, 0.0, 1.0],
                        x_direction: [1.0, 0.0, 0.0],
                    },
                })
                .unwrap();
            let operands = if stacked_first {
                alloc::vec![stacked, attached]
            } else {
                alloc::vec![attached, stacked]
            };
            let root = csg(&mut builder, CsgOp::Union, operands);
            let lowered =
                NativeSource::from_recipe(&builder.finish(root).unwrap(), &lowering()).unwrap();
            assert!(
                (lowered.volume().unwrap() - 2.0).abs() < 1e-12,
                "stacked first {stacked_first}: {}",
                lowered.volume().unwrap()
            );
        }
    }

    #[test]
    fn solids_nested_in_attached_children_stay_exactly_on_them() {
        // B stands on the host's cap as a block with another standing on
        // its own cap: that one is a unit above A, though composing out to
        // 2^53 would put it where A is.
        let (mut builder, host, a) = on_far_cap(|_, unit| unit);
        let unit = cuboid(&mut builder, [1.0; 3], [0.0; 3], 5);
        let on_unit = |builder: &mut RecipeBuilder, support, child, anchor| {
            builder
                .add_node(NodeKind::OnWorkplane {
                    support,
                    child,
                    attachment: WorkplaneAttachment {
                        surface: SurfaceSelector::EndCap,
                        anchor,
                        projection: [0.0, 0.0, 1.0],
                        x_direction: [1.0, 0.0, 0.0],
                    },
                })
                .unwrap()
        };
        let inner = on_unit(&mut builder, unit, unit, [0.0, 0.0, 1.0]);
        let b = on_unit(&mut builder, host, inner, [0.0, 0.0, 2.0_f64.powi(53)]);
        let root = csg(&mut builder, CsgOp::Union, alloc::vec![a, b]);
        let lowered =
            NativeSource::from_recipe(&builder.finish(root).unwrap(), &lowering()).unwrap();
        assert!((lowered.volume().unwrap() - 2.0).abs() < 1e-12);
    }

    #[test]
    fn solids_turned_alike_on_a_support_are_related_in_its_coordinates() {
        // Two squares turned alike, by a turn that is no signed
        // permutation, a unit apart along their own X on the cap of a
        // block at X = 2^53, where both frames round onto one.
        let far = 2.0_f64.powi(53);
        for first in [false, true] {
            let mut builder = RecipeBuilder::new();
            let host = cuboid(&mut builder, [4.0, 4.0, 1.0], [far, 0.0, 0.0], 3);
            let square = builder.add_profile(builders::rect_centered(0.25, 0.25).unwrap());
            let [a, b] = [0.0, 1.0].map(|x| {
                let child = builder
                    .add_node(NodeKind::Extrude {
                        profile: square,
                        placement: Placement3::from_axes(
                            [0.6, 0.8, 0.0],
                            [-0.8, 0.6, 0.0],
                            [0.0, 0.0, 1.0],
                            [x, 0.0, 0.0],
                        ),
                        height: 1.0,
                        caps: CapMode::Both,
                    })
                    .unwrap();
                builder
                    .add_node(NodeKind::OnWorkplane {
                        support: host,
                        child,
                        attachment: WorkplaneAttachment {
                            surface: SurfaceSelector::EndCap,
                            anchor: [far, 0.0, 1.0],
                            projection: [0.0, 0.0, 1.0],
                            x_direction: [1.0, 0.0, 0.0],
                        },
                    })
                    .unwrap()
            });
            let operands = if first {
                alloc::vec![b, a]
            } else {
                alloc::vec![a, b]
            };
            let root = csg(&mut builder, CsgOp::Union, operands);
            let lowered =
                NativeSource::from_recipe(&builder.finish(root).unwrap(), &lowering()).unwrap();
            assert!(
                (lowered.volume().unwrap() - 0.125).abs() < 1e-12,
                "{}",
                lowered.volume().unwrap()
            );
        }
    }

    #[test]
    fn circular_cutters_are_related_to_the_body_exactly() {
        // A block, and a cylinder whose profile's centre is a unit off its
        // own origin, both placed at X = 2^53 or at the origin: the hole
        // is a unit off the block's axis either way.
        let cut = |x: f64| {
            let mut builder = RecipeBuilder::new();
            let block = cuboid(&mut builder, [10.0; 3], [x, 0.0, 0.0], 3);
            let circle = builder.add_profile(
                builders::circle(1.0)
                    .unwrap()
                    .translated((1.0, 0.0))
                    .unwrap(),
            );
            let cutter = builder
                .add_node(NodeKind::Extrude {
                    profile: circle,
                    placement: Placement3::translate(x, 0.0, -1.0),
                    height: 12.0,
                    caps: CapMode::Both,
                })
                .unwrap();
            let root = csg(&mut builder, CsgOp::Difference, alloc::vec![block, cutter]);
            let lowered =
                NativeSource::lower_recipe(&builder.finish(root).unwrap(), &lowering()).unwrap();
            let [NativeOperation::ThroughCut { tool, .. }] = &lowered.operations[..] else {
                panic!("one through cut")
            };
            let axis = tool.surface().frame();
            (
                axis.rows.map(|row| row[3]),
                lowered.source.to_body().vertices().to_vec(),
            )
        };
        let (near, body) = cut(0.0);
        assert_eq!([near[0], near[1]], [1.0, 0.0]);
        let (far, far_body) = cut(2.0_f64.powi(53));
        assert_eq!(far, near);
        assert_eq!(far_body, body);
        // Both under one turn, which its transpose does not exactly undo:
        // the hole is still exactly a unit off the block's axis.
        let c = core::f64::consts::FRAC_1_SQRT_2;
        let turn = Placement3::from_axes([c, c, 0.0], [-c, c, 0.0], [0.0, 0.0, 1.0], [0.0; 3]);
        let mut builder = RecipeBuilder::new();
        let block = cuboid(&mut builder, [10.0; 3], [0.0; 3], 3);
        let circle = builder.add_profile(
            builders::circle(1.0)
                .unwrap()
                .translated((1.0, 0.0))
                .unwrap(),
        );
        let cutter = builder
            .add_node(NodeKind::Extrude {
                profile: circle,
                placement: Placement3::translate(0.0, 0.0, -1.0),
                height: 12.0,
                caps: CapMode::Both,
            })
            .unwrap();
        let [block, cutter] = [block, cutter].map(|child| {
            builder
                .add_node(NodeKind::Transform { child, xf: turn })
                .unwrap()
        });
        let root = csg(&mut builder, CsgOp::Difference, alloc::vec![block, cutter]);
        let lowered =
            NativeSource::lower_recipe(&builder.finish(root).unwrap(), &lowering()).unwrap();
        let [NativeOperation::ThroughCut { tool, .. }] = &lowered.operations[..] else {
            panic!("one through cut")
        };
        assert_eq!(tool.surface().frame().rows.map(|row| row[3]), near);
    }

    #[test]
    fn transforms_past_the_policy_are_refused() {
        // Quarter turns about alternate axes, none of which merge.
        let quarter = |k: usize| {
            let axes = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
            let (a, b) = ((k + 1) % 3, (k + 2) % 3);
            let mut columns = axes;
            columns[a] = axes[b];
            columns[b] = axes[a].map(|v| -v);
            Placement3::from_axes(columns[0], columns[1], columns[2], [0.0; 3])
        };
        let nested = |count: usize| {
            let mut builder = RecipeBuilder::new();
            let mut root = cuboid(&mut builder, [1.0; 3], [0.0; 3], 3);
            for k in 0..count {
                root = builder
                    .add_node(NodeKind::Transform {
                        child: root,
                        xf: quarter(k % 2),
                    })
                    .unwrap();
            }
            NativeSource::from_recipe(&builder.finish(root).unwrap(), &lowering())
        };
        assert!(nested(60).is_ok());
        assert!(matches!(
            nested(65),
            Err(NativeLoweringError::Depth { maximum: 64, .. })
        ));
    }

    #[test]
    fn quarter_turns_are_compared_as_authored() {
        // Under one turn no signed permutation is, a square turned by an
        // exact quarter turn and one turned by the `f64` quarter turn,
        // whose cosine is not quite zero, are turned differently, however
        // little, and refused; the same quarter turn in both is one square,
        // as is either turn composed into the outer one beforehand, where
        // both round to one placement.
        let outer =
            Placement3::from_axes([0.6, 0.8, 0.0], [-0.8, 0.6, 0.0], [0.0, 0.0, 1.0], [0.0; 3]);
        let quarter = |cos: f64| {
            Placement3::from_axes([cos, 1.0, 0.0], [-1.0, cos, 0.0], [0.0, 0.0, 1.0], [0.0; 3])
        };
        let float = core::f64::consts::FRAC_PI_2.cos();
        let union = |inner: [f64; 2], composed: bool| {
            let mut builder = RecipeBuilder::new();
            let square = builder.add_profile(builders::rect_centered(1.0, 1.0).unwrap());
            let [a, b] = inner.map(|cos| {
                let placement = if composed {
                    outer * quarter(cos)
                } else {
                    quarter(cos)
                };
                let child = builder
                    .add_node(NodeKind::Extrude {
                        profile: square,
                        placement,
                        height: 1.0,
                        caps: CapMode::Both,
                    })
                    .unwrap();
                if composed {
                    child
                } else {
                    builder
                        .add_node(NodeKind::Transform { child, xf: outer })
                        .unwrap()
                }
            });
            let root = csg(&mut builder, CsgOp::Union, alloc::vec![a, b]);
            NativeSource::from_recipe(&builder.finish(root).unwrap(), &lowering())
        };
        assert!(matches!(
            union([0.0, float], false),
            Err(NativeLoweringError::Boolean {
                error: NativeBooleanError::Orientation,
                ..
            })
        ));
        for (inner, composed) in [
            ([0.0, 0.0], false),
            ([float, float], false),
            ([0.0, float], true),
        ] {
            let lowered = union(inner, composed).unwrap();
            assert!((lowered.volume().unwrap() - 1.0).abs() < 1e-12);
        }
    }

    #[test]
    fn machined_solids_on_a_support_stay_exactly_on_it() {
        // Where each stands on the host's cap, exactly: a bored or passed
        // block keeps the block's frame, and so stands where it does.
        let placed = |stand: Stand<'_>| {
            let (builder, _, attached) = on_far_cap(stand);
            let recipe = builder.finish(attached).unwrap();
            let lowered = lower(&recipe, attached, &lowering(), 0, &mut Work::default()).unwrap();
            lowered.chain
        };
        let passages = |builder: &mut RecipeBuilder, base, at: &[f64], radius| {
            let passages = at
                .iter()
                .map(|&x| exedra_constructive::ir::Passage {
                    point: [x, 0.0, 0.0],
                    direction: [0.0, 0.0, 1.0],
                    radius,
                })
                .collect();
            builder
                .add_node(NodeKind::Passages {
                    base,
                    passages,
                    tag: None,
                    clearance: None,
                })
                .unwrap()
        };
        let bored = |builder: &mut RecipeBuilder, base| {
            builder
                .add_node(NodeKind::Bore {
                    base,
                    entry: [0.0, 0.0, 1.0],
                    direction: [0.0, 0.0, -1.0],
                    steps: alloc::vec![exedra_constructive::ir::BoreStep {
                        radius: 0.2,
                        end: BoreEnd::Through,
                    }],
                    tag: None,
                    clearance: None,
                })
                .unwrap()
        };
        let block = placed(&|_, unit| unit);
        assert_eq!(block.len(), 2);
        let stands: [(&str, Stand<'_>); 3] = [
            ("bore", &bored),
            ("passage", &|builder, unit| {
                passages(builder, unit, &[0.0], 0.2)
            }),
            ("passages", &|builder, unit| {
                passages(builder, unit, &[-0.25, 0.25], 0.1)
            }),
        ];
        for (name, stand) in stands {
            assert_eq!(placed(stand), block, "{name}");
        }
    }

    #[test]
    fn axis_aligned_booleans_lower_exactly() {
        // 4 x 4 x 2 and 2 x 2 x 4, overlapping in a 2 x 2 x 1 block.
        for (op, volume) in [
            (CsgOp::Union, 32.0 + 16.0 - 4.0),
            (CsgOp::Difference, 32.0 - 4.0),
            (CsgOp::Intersection, 4.0),
        ] {
            let mut builder = RecipeBuilder::new();
            let slab = cuboid(&mut builder, [4.0, 4.0, 2.0], [1.0, 1.0, 0.0], 3);
            let post = cuboid(&mut builder, [2.0, 2.0, 4.0], [2.0, 2.0, 1.0], 4);
            let root = csg(&mut builder, op, alloc::vec![slab, post]);
            let recipe = builder.finish(root).unwrap();
            let lowered = NativeSource::from_recipe(&recipe, &lowering()).unwrap();
            assert_eq!(lowered.family(), crate::NativeFamily::Body);
            assert!((lowered.volume().unwrap() - volume).abs() < 1e-12, "{op:?}");
            agree(both_ways(recipe), 1e-6);
        }
    }

    #[test]
    fn measured_bodies_are_not_the_unmeasured_source() {
        let mut builder = RecipeBuilder::new();
        let slab = cuboid(&mut builder, [4.0, 4.0, 2.0], [1.0, 1.0, 0.0], 3);
        let post = cuboid(&mut builder, [2.0, 2.0, 4.0], [2.0, 2.0, 1.0], 4);
        let root = csg(&mut builder, CsgOp::Union, alloc::vec![slab, post]);
        let measured =
            NativeSource::from_recipe(&builder.finish(root).unwrap(), &lowering()).unwrap();
        let unmeasured = NativeSource::from_body(measured.to_body(), measured.frame()).unwrap();
        assert!(measured.volume().is_ok() && unmeasured.volume().is_err());
        // A cache keyed by fingerprint must not answer one with the other's
        // measures.
        assert_ne!(measured.fingerprint(), unmeasured.fingerprint());
        let remeasured = NativeSource::from_measured_body(
            measured.to_body(),
            measured.frame(),
            Some([measured.volume().unwrap(), measured.surface_area().unwrap()]),
        )
        .unwrap();
        assert_eq!(measured.fingerprint(), remeasured.fingerprint());
    }

    #[test]
    fn circular_cutters_through_a_body_lower_to_bores() {
        let mut builder = RecipeBuilder::new();
        let slab = cuboid(&mut builder, [6.0, 4.0, 2.0], [0.0, 0.0, 0.0], 3);
        let bore = builder.add_profile(builders::circle(1.0).unwrap().tagged(SegTag(8)));
        let cutter = builder
            .add_node(NodeKind::Extrude {
                profile: bore,
                placement: Placement3::translate(1.0, 0.5, -1.0),
                height: 4.0,
                caps: CapMode::Both,
            })
            .unwrap();
        let root = csg(&mut builder, CsgOp::Difference, alloc::vec![slab, cutter]);
        let recipe = builder.finish(root).unwrap();
        let lowered = NativeSource::from_recipe(&recipe, &lowering()).unwrap();
        let exact = 48.0 - core::f64::consts::PI * 2.0;
        assert!((lowered.volume().unwrap() - exact).abs() < 1e-9 * exact);
        let body = lowered.to_body();
        assert!(
            body.faces().iter().any(|face| face.role == [SegTag(8)]),
            "the bore's wall carries the cutter's tag"
        );
        agree(both_ways(recipe), 2e-3);
    }

    /// A 0.2 square peg 0.3 tall on `support`, by `surface`, through
    /// `anchor` along +Z.
    fn peg_on(
        builder: &mut RecipeBuilder,
        support: NodeId,
        surface: SurfaceSelector,
        anchor: [f64; 2],
    ) -> NodeId {
        let square = builder.add_profile(builders::rect_centered(0.2, 0.2).unwrap());
        let child = builder
            .add_node(NodeKind::Extrude {
                profile: square,
                placement: Placement3::IDENTITY,
                height: 0.3,
                caps: CapMode::Both,
            })
            .unwrap();
        builder
            .add_node(NodeKind::OnWorkplane {
                support,
                child,
                attachment: WorkplaneAttachment {
                    surface,
                    anchor: [anchor[0], anchor[1], 0.0],
                    projection: [0.0, 0.0, 1.0],
                    x_direction: [1.0, 0.0, 0.0],
                },
            })
            .unwrap()
    }

    #[test]
    fn caps_are_followed_through_booleans() {
        // A labelled block bored through its caps.
        let bored = |builder: &mut RecipeBuilder| {
            let profile = builder.add_profile(builders::rect_centered(6.0, 4.0).unwrap());
            let label = builder.source_ref("block");
            let slab = builder
                .add_node(
                    Node::new(NodeKind::Extrude {
                        profile,
                        placement: Placement3::IDENTITY,
                        height: 2.0,
                        caps: CapMode::Both,
                    })
                    .with_source(label),
                )
                .unwrap();
            let bore = builder.add_profile(builders::circle(1.0).unwrap());
            let cutter = builder
                .add_node(NodeKind::Extrude {
                    profile: bore,
                    placement: Placement3::translate(1.0, 0.5, -1.0),
                    height: 4.0,
                    caps: CapMode::Both,
                })
                .unwrap();
            csg(builder, CsgOp::Difference, alloc::vec![slab, cutter])
        };
        let mut builder = RecipeBuilder::new();
        let root = bored(&mut builder);
        let lowered =
            NativeSource::lower_recipe(&builder.finish(root).unwrap(), &lowering()).unwrap();
        assert!(matches!(
            lowered.operations[..],
            [NativeOperation::ThroughCut { node, operand: 1, .. }] if node == root
        ));
        let labelled = |feature| {
            lowered
                .surfaces
                .iter()
                .filter(|(_, origin)| {
                    origin.feature == feature && origin.source.as_deref() == Some("block")
                })
                .count()
        };
        assert_eq!(
            [labelled(Feature::CapStart), labelled(Feature::CapEnd)],
            [1, 1]
        );

        // A peg on what remains of the end cap.
        let mut builder = RecipeBuilder::new();
        let support = bored(&mut builder);
        let surface = SurfaceSelector::SourceEndCap("block".into());
        let root = peg_on(&mut builder, support, surface, [-2.0, 0.0]);
        let recipe = builder.finish(root).unwrap();
        let lowered = NativeSource::lower_recipe(&recipe, &lowering()).unwrap();
        assert!(
            lowered.operations.is_empty(),
            "the block's cut built no peg"
        );
        let both = both_ways(recipe);
        assert!((both[1].1[0][2] - 2.0).abs() < 1e-12, "{both:?}");
        agree(both, 1e-6);

        // Two blocks side by side share one end cap plane, connected.
        let mut builder = RecipeBuilder::new();
        let left = cuboid(&mut builder, [2.0, 2.0, 1.0], [0.0, 0.0, 0.0], 3);
        let right = cuboid(&mut builder, [2.0, 2.0, 1.0], [2.0, 0.0, 0.0], 4);
        let support = csg(&mut builder, CsgOp::Union, alloc::vec![left, right]);
        let root = peg_on(&mut builder, support, SurfaceSelector::EndCap, [1.0, 0.5]);
        agree(both_ways(builder.finish(root).unwrap()), 1e-6);

        // Apart, their end caps are two patches, which neither way picks
        // between.
        let mut builder = RecipeBuilder::new();
        let left = cuboid(&mut builder, [2.0, 2.0, 1.0], [0.0, 0.0, 0.0], 3);
        let right = cuboid(&mut builder, [2.0, 2.0, 1.0], [3.0, 0.0, 0.0], 4);
        let support = csg(&mut builder, CsgOp::Union, alloc::vec![left, right]);
        let root = peg_on(&mut builder, support, SurfaceSelector::EndCap, [0.0, 0.0]);
        let recipe = builder.finish(root).unwrap();
        assert!(matches!(
            NativeSource::from_recipe(&recipe, &lowering()),
            Err(NativeLoweringError::Attachment {
                error: WorkplaneError::AmbiguousSelection,
                ..
            })
        ));
        let meshed = exedra_constructive::evaluate::evaluate(
            &recipe,
            &exedra_constructive::tessellate::EvalPolicy::default(),
        )
        .unwrap_err();
        assert!(matches!(
            meshed.error,
            exedra_constructive::tessellate::TessellateError::Attachment(failure)
                if failure.kind == WorkplaneError::AmbiguousSelection
        ));
    }

    /// A labelled 4 x 2 x 2 block, turned and moved, cut by `plane` in
    /// its parent's coordinates by a labelled node keeping `side`.
    fn bevelled(
        builder: &mut RecipeBuilder,
        plane: Plane3,
        side: PlaneSide,
        material: Option<exedra_constructive::ir::SlotId>,
    ) -> NodeId {
        let profile = builder.add_profile(builders::rect_centered(4.0, 2.0).unwrap());
        let block = builder.source_ref("block");
        let child = builder
            .add_node(
                Node::new(NodeKind::Extrude {
                    profile,
                    placement: Placement3::rotate_z_then_translate(0.3, 1.0, -1.0, 0.5),
                    height: 2.0,
                    caps: CapMode::Both,
                })
                .with_source(block),
            )
            .unwrap();
        let bevel = builder.source_ref("bevel");
        builder
            .add_node(
                Node::new(NodeKind::PlaneCut {
                    child,
                    plane,
                    side,
                    cap: exedra_constructive::section::CutCap {
                        region: 100,
                        material,
                        tag: None,
                    },
                })
                .with_source(bevel),
            )
            .unwrap()
    }

    const SLANT: Plane3 = Plane3 {
        normal: [1.0, 0.0, 1.0],
        distance: 3.5,
    };

    #[test]
    fn plane_cuts_lower_to_the_kept_half() {
        for side in [PlaneSide::Negative, PlaneSide::Positive] {
            let mut builder = RecipeBuilder::new();
            let cut = bevelled(&mut builder, SLANT, side, None);
            let root = builder
                .add_node(NodeKind::Transform {
                    child: cut,
                    xf: Placement3::rotate_z_then_translate(-0.7, 0.0, 2.0, 1.0),
                })
                .unwrap();
            let recipe = builder.finish(root).unwrap();
            let lowered = NativeSource::lower_recipe(&recipe, &lowering()).unwrap();
            assert_eq!(lowered.source.label(), Some("bevel"));
            assert!(matches!(
                lowered.operations[..],
                [NativeOperation::PlaneCut { node, ref report, .. }]
                    if node == cut && report.outcome == ClipOutcome::Clipped
            ));
            let cap = lowered
                .surfaces
                .iter()
                .find(|(_, origin)| origin.feature == Feature::PlaneCutCap)
                .unwrap();
            assert_eq!(cap.1.source.as_deref(), Some("bevel"));
            assert!(
                lowered
                    .surfaces
                    .iter()
                    .any(|(_, origin)| origin.feature == Feature::CapEnd)
            );
            agree(both_ways(recipe), 1e-6);
        }

        // A peg on what the cut leaves of the block's end cap.
        let mut builder = RecipeBuilder::new();
        let support = bevelled(&mut builder, SLANT, PlaneSide::Negative, None);
        let surface = SurfaceSelector::SourceEndCap("block".into());
        let root = peg_on(&mut builder, support, surface, [0.0, -1.0]);
        agree(both_ways(builder.finish(root).unwrap()), 1e-6);
    }

    #[test]
    fn faces_made_without_a_profile_carry_their_nodes_tags() {
        let tags = |recipe: Recipe, feature| {
            let lowered = NativeSource::lower_recipe(&recipe, &lowering()).unwrap();
            let body = lowered.source.to_body();
            let (face, _) = lowered
                .surfaces
                .iter()
                .find(|(_, origin)| origin.feature == feature)
                .unwrap();
            let all: Vec<_> = body.faces().iter().map(|face| face.role.clone()).collect();
            (all[face.index()].clone(), all)
        };
        // A tagged pocket: its floor and its walls, of an untagged region,
        // carry its tag.
        let mut builder = RecipeBuilder::new();
        let profile = builder.add_profile(builders::rect_centered(4.0, 2.0).unwrap());
        let base = builder.add_node(extrude(profile)).unwrap();
        let recess = builder.add_profile(builders::rect_centered(1.0, 1.0).unwrap());
        let root = builder
            .add_node(NodeKind::Pocket {
                base,
                profile: recess,
                end: ExtrusionEnd::End,
                depth: 0.5,
                tag: Some(SegTag(21)),
            })
            .unwrap();
        let (floor, all) = tags(builder.finish(root).unwrap(), Feature::PocketFloor);
        assert_eq!(floor, [SegTag(21)]);
        assert_eq!(all.iter().filter(|tags| **tags == [SegTag(21)]).count(), 5);
        // A cut with a tagged cap.
        let mut builder = RecipeBuilder::new();
        let profile = builder.add_profile(builders::rect_centered(4.0, 2.0).unwrap());
        let child = builder.add_node(extrude(profile)).unwrap();
        let root = builder
            .add_node(NodeKind::PlaneCut {
                child,
                plane: Plane3 {
                    normal: [1.0, 0.0, 1.0],
                    distance: 16.0,
                },
                side: PlaneSide::Negative,
                cap: exedra_constructive::section::CutCap {
                    region: 100,
                    material: None,
                    tag: Some(SegTag(22)),
                },
            })
            .unwrap();
        let (cap, _) = tags(builder.finish(root).unwrap(), Feature::PlaneCutCap);
        assert_eq!(cap, [SegTag(22)]);
    }

    #[test]
    fn plane_cuts_refuse_what_they_cannot_make_exactly() {
        let lower = |builder: RecipeBuilder, root| {
            NativeSource::from_recipe(&builder.finish(root).unwrap(), &lowering()).err()
        };
        // A cap material would be lost.
        let mut builder = RecipeBuilder::new();
        let slot = builder.material_slot("cut");
        let root = bevelled(&mut builder, SLANT, PlaneSide::Negative, Some(slot));
        assert_eq!(
            lower(builder, root),
            Some(NativeLoweringError::Unkept {
                node: root,
                request: UnkeptRequest::Material
            })
        );
        // Nothing on the kept side.
        let mut builder = RecipeBuilder::new();
        let plane = Plane3 {
            normal: [0.0, 0.0, 1.0],
            distance: -5.0,
        };
        let root = bevelled(&mut builder, plane, PlaneSide::Negative, None);
        assert_eq!(
            lower(builder, root),
            Some(NativeLoweringError::Empty { node: root })
        );
        // A curved wall.
        let mut builder = RecipeBuilder::new();
        let disk = builder.add_profile(builders::circle(1.0).unwrap());
        let child = builder.add_node(extrude(disk)).unwrap();
        let root = builder
            .add_node(NodeKind::PlaneCut {
                child,
                plane: SLANT,
                side: PlaneSide::Negative,
                cap: exedra_constructive::section::CutCap {
                    region: 100,
                    material: None,
                    tag: None,
                },
            })
            .unwrap();
        assert!(matches!(
            lower(builder, root),
            Some(NativeLoweringError::PlaneCut {
                node,
                error: ClipError::UnsupportedFace { .. },
            }) if node == root
        ));
    }

    /// A labelled 4 x 3 block, 2 tall, turned and moved, and its placement.
    fn turned_block(builder: &mut RecipeBuilder) -> (NodeId, Placement3) {
        let placement = Placement3::rotate_z_then_translate(0.4, 5.0, -2.0, 1.0);
        let profile = builder.add_profile(builders::rect_centered(4.0, 3.0).unwrap());
        let label = builder.source_ref("block");
        let block = builder
            .add_node(
                Node::new(NodeKind::Extrude {
                    profile,
                    placement,
                    height: 2.0,
                    caps: CapMode::Both,
                })
                .with_source(label),
            )
            .unwrap();
        (block, placement)
    }

    /// The native volume is `exact`, and both meshes' are within what
    /// chording circles changes of it, in the same box; and the native
    /// body's cylindrical walls are exactly `walls`, each a point on its
    /// axis, the axis's direction and the radius, in recipe coordinates,
    /// so that a cut in the wrong place or along the wrong axis, which
    /// could keep the volume and box, is caught.
    fn machined(recipe: Recipe, exact: f64, walls: &[([f64; 3], [f64; 3], f64)]) {
        let native = NativeSource::from_recipe(&recipe, &lowering()).unwrap();
        assert!((native.volume().unwrap() - exact).abs() < 1e-9 * exact);
        let mut found: Vec<_> = native
            .to_body()
            .faces()
            .iter()
            .filter_map(|face| match &face.surface {
                Surface::Cylinder(cylinder) => {
                    let frame = native.frame() * cylinder.frame();
                    let column = |k: usize| frame.rows.map(|row| row[k]);
                    Some((column(3), column(2), cylinder.radius()))
                }
                _ => None,
            })
            .collect();
        for &(point, direction, radius) in walls {
            let direction = normalize(direction).unwrap();
            let at = found.iter().position(|&(origin, axis, r)| {
                let across = sub(point, origin);
                let off_axis = sub(across, scale(axis, dot(across, axis)));
                (r - radius).abs() < 1e-12
                    && norm(cross(axis, direction)) < 1e-12
                    && norm(off_axis) < 1e-9
            });
            let at = at.unwrap_or_else(|| panic!("no wall {point:?} {direction:?} {radius}"));
            found.remove(at);
        }
        assert!(found.is_empty(), "walls nothing cut: {found:?}");
        let [(meshed, a), (realized, b)] = both_ways(recipe);
        for volume in [meshed, realized] {
            assert!(
                (volume - exact).abs() < 3e-2 * (24.0 - exact),
                "{volume} {exact}"
            );
        }
        for k in 0..2 {
            for axis in 0..3 {
                assert!((a[k][axis] - b[k][axis]).abs() < 1e-6, "{a:?} {b:?}");
            }
        }
    }

    #[test]
    fn bores_lower_to_exact_stepped_cuts() {
        use core::f64::consts::PI;
        use exedra_constructive::ir::{BoreStep, Passage};
        // A counterbore 1 wide and 0.5 deep, then a 0.5 bore stopping at
        // 1.5 or going through.
        for (last, removed) in [
            (BoreEnd::Depth(1.5), PI * (0.5 + 0.25)),
            (BoreEnd::Through, PI * (0.5 + 0.25 * 1.5)),
        ] {
            let mut builder = RecipeBuilder::new();
            let (base, at) = turned_block(&mut builder);
            let label = builder.source_ref("port");
            let root = builder
                .add_node(
                    Node::new(NodeKind::Bore {
                        base,
                        entry: at.transform_point([-0.5, 0.25, 2.0]),
                        direction: [0.0, 0.0, -1.0],
                        steps: alloc::vec![
                            BoreStep {
                                radius: 1.0,
                                end: BoreEnd::Depth(0.5),
                            },
                            BoreStep {
                                radius: 0.5,
                                end: last,
                            },
                        ],
                        tag: Some(SegTag(5)),
                        clearance: None,
                    })
                    .with_source(label),
                )
                .unwrap();
            let recipe = builder.finish(root).unwrap();
            let lowered = NativeSource::lower_recipe(&recipe, &lowering()).unwrap();
            assert!(matches!(
                lowered.operations[..],
                [NativeOperation::Bore { node, .. }] if node == root
            ));
            // The shoulder and any floor are the bore's, tagged; the
            // block's caps survive under its label.
            let body = lowered.source.to_body();
            let made: Vec<_> = lowered
                .surfaces
                .iter()
                .filter(|(_, origin)| origin.source.as_deref() == Some("port"))
                .map(|(face, origin)| (origin.feature, body.faces()[face.index()].role.clone()))
                .collect();
            let mut expected =
                alloc::vec![(Feature::BoreShoulder { step: 0 }, alloc::vec![SegTag(5)])];
            if last != BoreEnd::Through {
                expected.push((Feature::BoreFloor, alloc::vec![SegTag(5)]));
            }
            assert_eq!(made, expected);
            let entry = at.transform_point([-0.5, 0.25, 2.0]);
            let down = [0.0, 0.0, -1.0];
            machined(
                recipe,
                24.0 - removed,
                &[(entry, down, 1.0), (entry, down, 0.5)],
            );
        }
        // Two passages crossing along the block's height, and one across
        // it, alone.
        let mut builder = RecipeBuilder::new();
        let (base, at) = turned_block(&mut builder);
        let passages = [-0.5, 0.5].map(|x| Passage {
            point: at.transform_point([x, 0.0, 7.0]),
            direction: [0.0, 0.0, 1.0],
            radius: 1.0,
        });
        let root = builder
            .add_node(NodeKind::Passages {
                base,
                passages: passages.to_vec(),
                tag: None,
                clearance: None,
            })
            .unwrap();
        let recipe = builder.finish(root).unwrap();
        let lowered = NativeSource::lower_recipe(&recipe, &lowering()).unwrap();
        assert!(matches!(
            lowered.operations[..],
            [NativeOperation::Passages { node, .. }] if node == root
        ));
        let lens = 2.0 * 0.5_f64.acos() - 0.5 * 3.0_f64.sqrt();
        let walls = passages.map(|passage| (passage.point, passage.direction, passage.radius));
        machined(recipe, 24.0 - 2.0 * (2.0 * PI - lens), &walls);
        let mut builder = RecipeBuilder::new();
        let (base, at) = turned_block(&mut builder);
        let root = builder
            .add_node(NodeKind::Passages {
                base,
                passages: alloc::vec![Passage {
                    point: at.transform_point([0.0, 0.0, 1.0]),
                    direction: sub(
                        at.transform_point([1.0, 0.0, 1.0]),
                        at.transform_point([0.0, 0.0, 1.0])
                    ),
                    radius: 0.5,
                }],
                tag: None,
                clearance: None,
            })
            .unwrap();
        let recipe = builder.finish(root).unwrap();
        let lowered = NativeSource::lower_recipe(&recipe, &lowering()).unwrap();
        assert!(matches!(
            lowered.operations[..],
            [NativeOperation::Passage { node, .. }] if node == root
        ));
        let across = at.transform_vector([1.0, 0.0, 0.0]);
        let wall = (at.transform_point([0.0, 0.0, 1.0]), across, 0.5);
        machined(recipe, 24.0 - PI * 0.25 * 4.0, &[wall]);
        // A passage 0.25 from the block's side passes the default clearance
        // and is refused where it asks for 0.5.
        for (clearance, cut) in [(None, true), (Some(0.5), false)] {
            let mut builder = RecipeBuilder::new();
            let (base, at) = turned_block(&mut builder);
            let root = builder
                .add_node(NodeKind::Passages {
                    base,
                    passages: alloc::vec![Passage {
                        point: at.transform_point([1.25, 0.0, 1.0]),
                        direction: [0.0, 0.0, 1.0],
                        radius: 0.5,
                    }],
                    tag: None,
                    clearance,
                })
                .unwrap();
            let lowered = NativeSource::from_recipe(&builder.finish(root).unwrap(), &lowering());
            assert_eq!(lowered.is_ok(), cut, "{lowered:?}");
            if !cut {
                assert!(matches!(
                    lowered,
                    Err(NativeLoweringError::Passages {
                        error: PassageError::Machining(MachiningError::Clearance { .. }),
                        ..
                    })
                ));
            }
        }
        // A bore whose entry is off the block's surface.
        let mut builder = RecipeBuilder::new();
        let (base, at) = turned_block(&mut builder);
        let root = builder
            .add_node(NodeKind::Bore {
                base,
                entry: at.transform_point([0.0, 0.0, 1.5]),
                direction: [0.0, 0.0, -1.0],
                steps: alloc::vec![BoreStep {
                    radius: 0.5,
                    end: BoreEnd::Depth(0.5),
                }],
                tag: None,
                clearance: None,
            })
            .unwrap();
        assert!(matches!(
            NativeSource::from_recipe(&builder.finish(root).unwrap(), &lowering()),
            Err(NativeLoweringError::Bore {
                node,
                error: BoreError::Entry { .. },
            }) if node == root
        ));
    }

    #[test]
    fn caps_merged_into_one_face_are_not_selected_alone() {
        // Two labelled blocks side by side: their end caps merge into one
        // native face, which cannot stand for either cap.
        let union = |builder: &mut RecipeBuilder| {
            let mut blocks = alloc::vec![];
            for (label, x) in [("left", 0.0), ("right", 2.0)] {
                let profile = builder.add_profile(builders::rect_centered(2.0, 2.0).unwrap());
                let source = builder.source_ref(label);
                let block = Node::new(NodeKind::Extrude {
                    profile,
                    placement: Placement3::translate(x, 0.0, 0.0),
                    height: 1.0,
                    caps: CapMode::Both,
                });
                blocks.push(builder.add_node(block.with_source(source)).unwrap());
            }
            csg(builder, CsgOp::Union, blocks)
        };
        let mut builder = RecipeBuilder::new();
        let root = union(&mut builder);
        let lowered =
            NativeSource::lower_recipe(&builder.finish(root).unwrap(), &lowering()).unwrap();
        // Their end caps, and their start caps.
        assert_eq!(lowered.merged.len(), 2);
        let mut builder = RecipeBuilder::new();
        let support = union(&mut builder);
        let surface = SurfaceSelector::SourceEndCap("left".into());
        let root = peg_on(&mut builder, support, surface, [0.0, 0.0]);
        assert_eq!(
            NativeSource::from_recipe(&builder.finish(root).unwrap(), &lowering()).err(),
            Some(NativeLoweringError::Unkept {
                node: root,
                request: UnkeptRequest::MergedSurface
            })
        );
    }

    #[test]
    fn domes_about_their_axis_lower_to_spheres() {
        // A cap 1.5 tall of a sphere of radius 2, its arc about a center on
        // the axis. Its rim is at radius sqrt(3.75), so the bulge arc
        // between the same ends has its circle's center off the axis by
        // rounding, and no regular revolution.
        let profile = Profile2::simple(
            Loop2::new(alloc::vec![
                Seg2::line((3.75_f64.sqrt(), 0.0)),
                Seg2::arc_centered((0.0, 1.5), (0.0, -0.5), false),
                Seg2::line((0.0, 0.0)),
            ])
            .unwrap(),
        )
        .unwrap();
        let mut builder = RecipeBuilder::new();
        let profile = builder.add_profile(profile);
        let root = builder
            .add_node(NodeKind::Revolve {
                profile,
                placement: Placement3::translate(1.0, 2.0, 3.0),
                sweep: core::f64::consts::TAU,
                caps: CapMode::Both,
            })
            .unwrap();
        let recipe = builder.finish(root).unwrap();
        let native = NativeSource::from_recipe(&recipe, &lowering()).unwrap();
        assert!(
            native
                .to_body()
                .faces()
                .iter()
                .any(|face| matches!(face.surface, Surface::Sphere(_)))
        );
        let exact = core::f64::consts::PI * 1.5 * 1.5 * (3.0 * 2.0 - 1.5) / 3.0;
        assert!((native.volume().unwrap() - exact).abs() < 1e-9 * exact);
        // Both meshes chord the sphere and the turn.
        let [(meshed, a), (realized, b)] = both_ways(recipe);
        for volume in [meshed, realized] {
            assert!((volume - exact).abs() < 2e-2 * exact, "{volume} {exact}");
        }
        for k in 0..2 {
            for axis in 0..3 {
                assert!((a[k][axis] - b[k][axis]).abs() < 0.1, "{a:?} {b:?}");
            }
        }
    }

    #[test]
    fn axial_finishes_lower_to_exact_corners() {
        use exedra_constructive::ir::CornerFinish;
        const SIDE: SegTag = SegTag(7);
        // A turned block, labelled, with its sides tagged by `tags`.
        let block = |builder: &mut RecipeBuilder, tags: [SegTag; 4]| {
            let corners = [(2.0, -1.0), (2.0, 1.0), (-2.0, 1.0), (-2.0, -1.0)];
            let segs = corners
                .into_iter()
                .zip(tags)
                .map(|(to, tag)| Seg2::line(to).tagged(tag))
                .collect();
            let profile = builder.add_profile(Profile2::simple(Loop2::new(segs).unwrap()).unwrap());
            let label = builder.source_ref("block");
            builder
                .add_node(
                    Node::new(NodeKind::Extrude {
                        profile,
                        placement: Placement3::rotate_z_then_translate(0.3, 1.0, 2.0, -1.0),
                        height: 3.0,
                        caps: CapMode::Both,
                    })
                    .with_source(label),
                )
                .unwrap()
        };
        let finished = |builder: &mut RecipeBuilder, base, finish| {
            builder
                .add_node(NodeKind::AxialFinish {
                    base,
                    tag: SIDE,
                    finish,
                    transition: Some(SegTag(8)),
                })
                .unwrap()
        };
        // Every corner filleted: an exact extrusion, its four fillets
        // tagged as transitions.
        let mut builder = RecipeBuilder::new();
        let base = block(&mut builder, [SIDE; 4]);
        let root = finished(&mut builder, base, CornerFinish::Fillet { radius: 0.5 });
        let recipe = builder.finish(root).unwrap();
        let native = NativeSource::from_recipe(&recipe, &lowering()).unwrap();
        let extrusion = native.as_extrusion().unwrap();
        assert_eq!(extrusion.faces_tagged(SegTag(8)).count(), 4);
        let exact = (8.0 - (1.0 - core::f64::consts::PI / 4.0)) * 3.0;
        assert!((native.volume().unwrap() - exact).abs() < 1e-9 * exact);
        let [(meshed, a), (realized, b)] = both_ways(recipe);
        for volume in [meshed, realized] {
            assert!((volume - exact).abs() < 5e-3 * exact, "{volume} {exact}");
        }
        for k in 0..2 {
            for axis in 0..3 {
                assert!((a[k][axis] - b[k][axis]).abs() < 1e-6, "{a:?} {b:?}");
            }
        }
        // One tagged corner chamfered, then pocketed, and a peg on the
        // block's end cap.
        let pocketed = |builder: &mut RecipeBuilder| {
            let base = block(builder, [SIDE, SIDE, SegTag(1), SegTag(2)]);
            let base = finished(builder, base, CornerFinish::Chamfer { distance: 0.5 });
            let recess = builder.add_profile(builders::rect_centered(1.0, 1.0).unwrap());
            builder
                .add_node(NodeKind::Pocket {
                    base,
                    profile: recess,
                    end: ExtrusionEnd::End,
                    depth: 1.0,
                    tag: None,
                })
                .unwrap()
        };
        let mut builder = RecipeBuilder::new();
        let root = pocketed(&mut builder);
        let native = NativeSource::from_recipe(&builder.finish(root).unwrap(), &lowering());
        let exact = (8.0 - 0.125) * 3.0 - 1.0;
        assert!((native.unwrap().volume().unwrap() - exact).abs() < 1e-9 * exact);
        let mut builder = RecipeBuilder::new();
        let support = pocketed(&mut builder);
        let surface = SurfaceSelector::SourceEndCap("block".into());
        let root = peg_on(&mut builder, support, surface, [2.5, 1.0]);
        agree(both_ways(builder.finish(root).unwrap()), 1e-6);
        // A tag that meets at no corner.
        let mut builder = RecipeBuilder::new();
        let base = block(&mut builder, [SIDE, SegTag(1), SIDE, SegTag(2)]);
        let root = finished(&mut builder, base, CornerFinish::Fillet { radius: 0.5 });
        assert_eq!(
            NativeSource::from_recipe(&builder.finish(root).unwrap(), &lowering()).err(),
            Some(NativeLoweringError::FinishSelection {
                node: root,
                error: axial_finish::AxialFinishError::NoCorners { tag: SIDE }
            })
        );
    }

    #[test]
    fn booleans_refuse_what_they_cannot_make_exactly() {
        let refusal = |build: &dyn Fn(&mut RecipeBuilder) -> NodeId| {
            let mut builder = RecipeBuilder::new();
            let root = build(&mut builder);
            NativeSource::from_recipe(&builder.finish(root).unwrap(), &lowering()).err()
        };
        // A circular cutter stopping inside the body is no through cut.
        assert!(matches!(
            refusal(&|builder| {
                let slab = cuboid(builder, [6.0, 4.0, 2.0], [0.0; 3], 3);
                let bore = builder.add_profile(builders::circle(1.0).unwrap());
                let cutter = builder
                    .add_node(NodeKind::Extrude {
                        profile: bore,
                        placement: Placement3::translate(1.0, 0.5, 1.0),
                        height: 4.0,
                        caps: CapMode::Both,
                    })
                    .unwrap();
                csg(builder, CsgOp::Difference, alloc::vec![slab, cutter])
            }),
            Some(NativeLoweringError::Boolean {
                operand: 1,
                error: NativeBooleanError::Rectilinear(RectilinearError::UnsupportedFace { .. }),
                ..
            })
        ));
        // Two arcs of nearly one circle are not that circle's cylinder.
        assert!(matches!(
            refusal(&|builder| {
                let slab = cuboid(builder, [10.0, 10.0, 2.0], [0.0; 3], 3);
                let lens = builder.add_profile(
                    Profile2::simple(
                        Loop2::new(alloc::vec![
                            Seg2::arc((1.0, 0.0), 1.0),
                            Seg2::arc((-1.0, 0.0), 0.95),
                        ])
                        .unwrap(),
                    )
                    .unwrap(),
                );
                let cutter = builder
                    .add_node(NodeKind::Extrude {
                        profile: lens,
                        placement: Placement3::translate(0.0, 0.0, -1.0),
                        height: 4.0,
                        caps: CapMode::Both,
                    })
                    .unwrap();
                csg(builder, CsgOp::Difference, alloc::vec![slab, cutter])
            }),
            Some(NativeLoweringError::Boolean {
                operand: 1,
                error: NativeBooleanError::Rectilinear(RectilinearError::UnsupportedFace { .. }),
                ..
            })
        ));
        // Turned operands have no common axis-aligned arrangement.
        assert!(matches!(
            refusal(&|builder| {
                let slab = cuboid(builder, [4.0, 4.0, 2.0], [0.0; 3], 3);
                let post = cuboid(builder, [1.0, 1.0, 4.0], [0.0; 3], 4);
                let turned = builder
                    .add_node(NodeKind::Transform {
                        child: post,
                        xf: Placement3::rotate_z_then_translate(0.3, 0.0, 0.0, 0.0),
                    })
                    .unwrap();
                csg(builder, CsgOp::Union, alloc::vec![slab, turned])
            }),
            Some(NativeLoweringError::Boolean {
                error: NativeBooleanError::Orientation,
                ..
            })
        ));
        // Disjoint operands have no material in common.
        assert!(matches!(
            refusal(&|builder| {
                let a = cuboid(builder, [1.0, 1.0, 1.0], [0.0; 3], 3);
                let b = cuboid(builder, [1.0, 1.0, 1.0], [5.0, 0.0, 0.0], 4);
                csg(builder, CsgOp::Intersection, alloc::vec![a, b])
            }),
            Some(NativeLoweringError::Boolean {
                error: NativeBooleanError::Empty,
                ..
            })
        ));
    }

    #[test]
    fn operands_shared_by_several_nodes_are_built_once() {
        // Each union joins the one before with itself: 2^40 paths down
        // to the block, but 40 nodes.
        let mut builder = RecipeBuilder::new();
        let mut root = cuboid(&mut builder, [1.0, 1.0, 1.0], [0.0; 3], 3);
        for _ in 0..40 {
            root = csg(&mut builder, CsgOp::Union, alloc::vec![root, root]);
        }
        let lowered =
            NativeSource::lower_recipe(&builder.finish(root).unwrap(), &lowering()).unwrap();
        assert!((lowered.source.volume().unwrap() - 1.0).abs() < 1e-12);
        assert_eq!(lowered.operations.len(), 40, "one arrangement a union");
        // Shared or not, a path nesting past the policy is refused.
        let mut builder = RecipeBuilder::new();
        let unit = cuboid(&mut builder, [1.0, 1.0, 1.0], [0.0; 3], 3);
        let mut root = unit;
        for _ in 0..100 {
            root = csg(&mut builder, CsgOp::Union, alloc::vec![root, root]);
        }
        assert!(matches!(
            NativeSource::from_recipe(&builder.finish(root).unwrap(), &lowering()),
            Err(NativeLoweringError::Depth { maximum: 64, .. })
        ));
    }

    #[test]
    fn supports_shared_with_the_solid_are_built_once() {
        let attach = |builder: &mut RecipeBuilder, support, child, surface| {
            builder
                .add_node(NodeKind::OnWorkplane {
                    support,
                    child,
                    attachment: WorkplaneAttachment {
                        surface,
                        anchor: [0.0; 3],
                        projection: [0.0, 0.0, 1.0],
                        x_direction: [1.0, 0.0, 0.0],
                    },
                })
                .unwrap()
        };
        // Stacked bosses, as the authoring bridge writes them: each solid
        // the one before united with a boss on its start cap, so the one
        // before is both an operand and the boss's support.
        let mut builder = RecipeBuilder::new();
        let mut stack = cuboid(&mut builder, [4.0, 4.0, 2.0], [0.0; 3], 3);
        let square = builder.add_profile(builders::rect_centered(1.0, 1.0).unwrap());
        for _ in 0..30 {
            let boss = builder
                .add_node(NodeKind::Extrude {
                    profile: square,
                    placement: Placement3::IDENTITY,
                    height: 1.0,
                    caps: CapMode::Both,
                })
                .unwrap();
            let boss = attach(&mut builder, stack, boss, SurfaceSelector::StartCap);
            stack = csg(&mut builder, CsgOp::Union, alloc::vec![stack, boss]);
        }
        let recipe = builder.finish(stack).unwrap();
        let mut work = Work::default();
        let lowered = lower(&recipe, stack, &lowering(), 0, &mut work).unwrap();
        assert!((lowered.source.volume().unwrap() - 33.0).abs() < 1e-12);
        // Each solid is reached at no more depths than the stack is deep,
        // and its operations are one arrangement a union.
        assert!(work.built.len() <= 31 * 64, "{}", work.built.len());
        assert_eq!(work.operations((stack, 0)).len(), 30);
        // A node standing on itself, again and again.
        let mut builder = RecipeBuilder::new();
        let mut node = cuboid(&mut builder, [1.0, 1.0, 1.0], [0.0; 3], 3);
        for _ in 0..30 {
            node = attach(&mut builder, node, node, SurfaceSelector::EndCap);
        }
        let recipe = builder.finish(node).unwrap();
        let mut work = Work::default();
        lower(&recipe, node, &lowering(), 0, &mut work).unwrap();
        assert!(work.built.len() <= 31 * 64, "{}", work.built.len());
    }

    #[test]
    fn nesting_past_the_policy_is_refused() {
        // Each union's first operand is the union before it.
        let mut builder = RecipeBuilder::new();
        let unit = cuboid(&mut builder, [1.0, 1.0, 1.0], [0.0; 3], 3);
        let mut root = unit;
        for _ in 0..100 {
            root = csg(&mut builder, CsgOp::Union, alloc::vec![root, unit]);
        }
        let recipe = builder.finish(root).unwrap();
        assert!(matches!(
            NativeSource::from_recipe(&recipe, &lowering()),
            Err(NativeLoweringError::Depth { maximum: 64, .. })
        ));
    }

    #[test]
    fn sweeps_lower_with_constructive_framing() {
        // An off-center section around a bend: a mirrored or rolled frame
        // would move it to the other side, changing the volume and box.
        let mut builder = RecipeBuilder::new();
        let section = builder.add_profile(
            builders::rect_centered(4.0, 2.0)
                .unwrap()
                .translated((3.0, 1.0))
                .unwrap(),
        );
        let path = exedra_constructive::path::PathCursor3::new([0.0; 3], [0.0, 1.0, 0.0])
            .line_by([0.0, 10.0, 0.0])
            .tangent_arc(20.0, core::f64::consts::FRAC_PI_2, [0.0, 0.0, 1.0])
            .line_by([-10.0, 0.0, 0.0])
            .finish([1.0, 0.0, 0.0])
            .unwrap();
        let leaf = builder
            .add_node(NodeKind::Sweep {
                profile: section,
                path,
                section: SectionLaw::IDENTITY,
                caps: CapMode::Both,
            })
            .unwrap();
        let root = builder
            .add_node(NodeKind::Transform {
                child: leaf,
                xf: Placement3::translate(0.0, 0.0, 5.0),
            })
            .unwrap();
        agree(both_ways(builder.finish(root).unwrap()), 0.05);
    }

    #[test]
    fn ruled_lofts_lower_through_their_placed_sections() {
        let mut builder = RecipeBuilder::new();
        let base = builder.add_profile(builders::rect_centered(4.0, 4.0).unwrap());
        let top = builder.add_profile(builders::rect_centered(2.0, 6.0).unwrap());
        let root = builder
            .add_node(NodeKind::Loft {
                sections: alloc::vec![
                    exedra_constructive::ir::LoftSection::new(Placement3::IDENTITY, base),
                    exedra_constructive::ir::LoftSection::new(
                        Placement3::translate(1.0, 0.0, 5.0),
                        top
                    ),
                ],
                policy: Interpolation::Ruled,
                caps: CapMode::Both,
            })
            .unwrap();
        agree(both_ways(builder.finish(root).unwrap()), 1e-4);
    }

    #[test]
    fn what_native_construction_would_not_keep_is_refused_by_node() {
        let lower = |builder: RecipeBuilder, root| {
            NativeSource::from_recipe(&builder.finish(root).unwrap(), &lowering()).err()
        };
        // An operation with no native construction.
        let mut builder = RecipeBuilder::new();
        let profile = builder.add_profile(plate());
        let a = builder.add_node(extrude(profile)).unwrap();
        let root = builder
            .add_node(NodeKind::Mirror {
                child: a,
                plane: Plane3 {
                    normal: [1.0, 0.0, 0.0],
                    distance: 0.0,
                },
            })
            .unwrap();
        assert_eq!(
            lower(builder, root),
            Some(NativeLoweringError::Unsupported { node: root })
        );
        // A material binding, and open caps.
        let mut builder = RecipeBuilder::new();
        let profile = builder.add_profile(plate());
        let slot = builder.material_slot("steel");
        let kind = extrude(profile);
        let root = builder
            .add_node(Node {
                material: Some(slot),
                ..Node::new(kind)
            })
            .unwrap();
        assert_eq!(
            lower(builder, root),
            Some(NativeLoweringError::Unkept {
                node: root,
                request: UnkeptRequest::Material
            })
        );
        let mut builder = RecipeBuilder::new();
        let profile = builder.add_profile(plate());
        let root = builder
            .add_node(NodeKind::Extrude {
                profile,
                placement: Placement3::IDENTITY,
                height: 1.0,
                caps: CapMode::Start,
            })
            .unwrap();
        assert_eq!(
            lower(builder, root),
            Some(NativeLoweringError::Unkept {
                node: root,
                request: UnkeptRequest::OpenCaps
            })
        );
        // A policy-defined segment, and a placement that is not rigid.
        let mut builder = RecipeBuilder::new();
        let policy_id = builder.curve_policy("spec.transition@1");
        let profile = builder.add_profile(
            Profile2::simple(
                Loop2::new(alloc::vec![
                    Seg2::line((2.0, 0.0)),
                    Seg2::policy((0.0, 0.0), policy_id, SegKind::Arc { bulge: 0.5 }),
                ])
                .unwrap(),
            )
            .unwrap(),
        );
        let kind = extrude(profile);
        let root = builder.add_node(kind).unwrap();
        assert!(matches!(
            lower(builder, root),
            Some(NativeLoweringError::Profile {
                error: ToProfileError::PolicyDefined { hole: None, seg: 1 },
                ..
            })
        ));
        let mut builder = RecipeBuilder::new();
        let profile = builder.add_profile(plate());
        let kind = extrude(profile);
        let leaf = builder.add_node(kind).unwrap();
        let root = builder
            .add_node(NodeKind::Transform {
                child: leaf,
                xf: Placement3::from_axes(
                    [2.0, 0.0, 0.0],
                    [0.0, 1.0, 0.0],
                    [0.0, 0.0, 1.0],
                    [0.0; 3],
                ),
            })
            .unwrap();
        assert!(matches!(
            lower(builder, root),
            Some(NativeLoweringError::Transform {
                node,
                error: FrameError::NonUnitAxis { axis: 0, .. },
            }) if node == root
        ));
        // A placement of its own that is not rigid is its construction's.
        let mut builder = RecipeBuilder::new();
        let profile = builder.add_profile(plate());
        let root = builder
            .add_node(NodeKind::Extrude {
                profile,
                placement: Placement3::from_axes(
                    [-1.0, 0.0, 0.0],
                    [0.0, 1.0, 0.0],
                    [0.0, 0.0, 1.0],
                    [0.0; 3],
                ),
                height: 1.0,
                caps: CapMode::Both,
            })
            .unwrap();
        assert!(matches!(
            lower(builder, root),
            Some(NativeLoweringError::Extrusion {
                node,
                error: ExtrusionError::SingularFrame(_),
            }) if node == root
        ));
    }

    #[test]
    fn transforms_that_are_not_rigid_are_refused_by_node() {
        let scale =
            Placement3::from_axes([2.0, 0.0, 0.0], [0.0, 2.0, 0.0], [0.0, 0.0, 2.0], [0.0; 3]);
        let mirror = Placement3::from_axes(
            [-1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            [1.0, 0.0, 0.0],
        );
        for xf in [scale, mirror] {
            // Over a Boolean, whose body only the transform would move, and
            // under one, over a leaf.
            let mut builder = RecipeBuilder::new();
            let slab = cuboid(&mut builder, [4.0, 4.0, 2.0], [1.0, 1.0, 0.0], 3);
            let post = cuboid(&mut builder, [2.0, 2.0, 4.0], [2.0, 2.0, 1.0], 4);
            let cut = csg(&mut builder, CsgOp::Difference, alloc::vec![slab, post]);
            let over = builder
                .add_node(NodeKind::Transform { child: cut, xf })
                .unwrap();
            let recipe = builder.finish(over).unwrap();
            assert!(
                matches!(
                    NativeSource::from_recipe(&recipe, &lowering()),
                    Err(NativeLoweringError::Transform { node, .. }) if node == over
                ),
                "{xf:?}"
            );
            let mut builder = RecipeBuilder::new();
            let slab = cuboid(&mut builder, [4.0, 4.0, 2.0], [1.0, 1.0, 0.0], 3);
            let under = builder
                .add_node(NodeKind::Transform { child: slab, xf })
                .unwrap();
            let post = cuboid(&mut builder, [2.0, 2.0, 4.0], [2.0, 2.0, 1.0], 4);
            let root = csg(&mut builder, CsgOp::Union, alloc::vec![post, under]);
            assert!(
                matches!(
                    NativeSource::from_recipe(&builder.finish(root).unwrap(), &lowering()),
                    Err(NativeLoweringError::Transform { node, .. }) if node == under
                ),
                "{xf:?}"
            );
        }
        // Transforms that undo each other's scale compose to a rigid one,
        // but the first is already refused.
        let mut builder = RecipeBuilder::new();
        let slab = cuboid(&mut builder, [4.0, 4.0, 2.0], [1.0, 1.0, 0.0], 3);
        let half =
            Placement3::from_axes([0.5, 0.0, 0.0], [0.0, 0.5, 0.0], [0.0, 0.0, 0.5], [0.0; 3]);
        let inner = builder
            .add_node(NodeKind::Transform {
                child: slab,
                xf: half,
            })
            .unwrap();
        let root = builder
            .add_node(NodeKind::Transform {
                child: inner,
                xf: scale,
            })
            .unwrap();
        assert!(matches!(
            NativeSource::from_recipe(&builder.finish(root).unwrap(), &lowering()),
            Err(NativeLoweringError::Transform { node, .. }) if node == root
        ));
    }
}
