// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! The constructive recipe IR: immutable, content-addressed, evaluated.
//!
//! A [`Recipe`] is a frozen DAG of constructive nodes over a table of
//! validated profiles. Recipes are built through [`RecipeBuilder`], which
//! enforces children-before-parent ordering (so cycles cannot exist) and
//! validates every node's parameters at insertion; [`RecipeBuilder::finish`]
//! freezes the recipe and computes content fingerprints bottom-up.
//!
//! ## Identity
//!
//! Every node has two identities with different jobs:
//!
//! - A **fingerprint** ([`Recipe::fingerprint`]): a 128-bit FNV-1a hash over
//!   the node's canonical bytes, its children's fingerprints, and
//!   [`crate::EVAL_SCHEMA_VERSION`]. Equal fingerprints mean equal evaluated
//!   geometry; fingerprints key caches.
//! - An optional **source reference** ([`SourceId`]): an opaque
//!   frontend-assigned string, interned per recipe. Source references give
//!   provenance continuity across recipe edits and are never parsed here.

use alloc::collections::BTreeMap;
use alloc::string::String;
use alloc::vec::Vec;
use exedra_mesh_ops::{RoundKind, RoundPolicy};

use crate::chart::{ChartError, SurfaceChart};
use crate::edge_finish::EdgeSelection;
use crate::len_u32;
use crate::profile::{CanonBytes, Profile2};

/// Index of a profile in its recipe.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct ProfileId(pub u32);

/// Index of a node in its recipe. Children always have smaller indices
/// than their parents.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct NodeId(pub u32);

/// Interned opaque source reference supplied by a frontend.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
pub struct SourceId(pub u32);

/// Interned material-slot name.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
pub struct SlotId(pub u32);

/// Interned opaque curve-policy reference (for example
/// `"spec.front-transition@1"`). The policy's meaning lives in the
/// frontend; this workspace records and reports it without interpreting it.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
pub struct PolicyId(pub u32);

/// Index of an imported mesh in its recipe.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
pub struct ImportId(pub u32);

/// A 128-bit content fingerprint.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
pub struct Fingerprint(pub u128);

/// Shared geometric placement and plane representations.
pub use exedra_math::{FrameError, Placement3, Plane3};
/// Shared kernel texture-coordinate mappings.
pub use exedra_mesh::uv_mapping::{
    BoxUv, PerspectiveUv, UvFrame, UvMapping, UvMappingOptions, UvPolePolicy, UvProjection,
    UvSeamPolicy, UvSet, UvTransform,
};
/// One plane-selected displacement for [`NodeKind::StretchVertices`].
pub use exedra_mesh_ops::stretch::VertexStretchStep;

/// One end of an extrusion: its start cap, at the profile, or its end cap,
/// at the full height.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum ExtrusionEnd {
    /// The cap in the profile's plane.
    Start,
    /// The cap at the extrusion's height.
    End,
}

/// Where one part of a [`NodeKind::Bore`] ends, along the bore from its
/// entry.
#[derive(Copy, Clone, Debug, PartialEq)]
pub enum BoreEnd {
    /// At this distance from the entry, beyond the part before.
    Depth(f64),
    /// Through the far side of the body; only the last part ends so.
    Through,
}

/// One coaxial part of a [`NodeKind::Bore`], from the entry inward.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct BoreStep {
    /// Positive radius, smaller than the part before's.
    pub radius: f64,
    /// Where the part ends.
    pub end: BoreEnd,
}

/// One circular passage of a [`NodeKind::Passages`]: the infinite
/// cylinder about a line.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct Passage {
    /// A point on the axis.
    pub point: [f64; 3],
    /// The axis's direction, of any length.
    pub direction: [f64; 3],
    /// Positive radius.
    pub radius: f64,
}

/// How a [`NodeKind::AxialFinish`] treats each corner it finishes.
#[derive(Copy, Clone, Debug, PartialEq)]
pub enum CornerFinish {
    /// A tangent arc of this positive radius.
    Fillet {
        /// Radius.
        radius: f64,
    },
    /// A straight cut this positive distance back along each side.
    Chamfer {
        /// Setback along each side.
        distance: f64,
    },
}

impl CornerFinish {
    /// The radius or setback.
    #[must_use]
    pub const fn size(self) -> f64 {
        match self {
            Self::Fillet { radius } => radius,
            Self::Chamfer { distance } => distance,
        }
    }
}

/// The most parts a [`NodeKind::Bore`] has.
pub const MAX_BORE_STEPS: usize = 256;

/// The most cylinders a [`NodeKind::Passages`] cuts.
pub const MAX_PASSAGES: usize = 32;

/// Which caps an extrusion or revolution closes.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub enum CapMode {
    /// Close both ends (a solid).
    #[default]
    Both,
    /// Close only the start cap.
    Start,
    /// Close only the end cap.
    End,
    /// Leave both ends open (a shell).
    None,
}

/// Loft interpolation policy. Both policies use authored loop/segment order
/// for correspondence; neither guesses seams or matches unrelated sections.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
#[non_exhaustive]
pub enum LoftPolicy {
    /// Ruled surface between equal-segment-count sections.
    #[default]
    Ruled,
    /// C1 cubic interpolation through corresponding placed profile samples.
    /// Section indices are uniformly spaced parameters. Interior tangents
    /// are centered differences; endpoint tangents are one-sided secants.
    /// Source segment boundaries are landmarks. Use
    /// [`crate::profile::Loop2::with_seam`] to author a different first segment.
    /// Sampling and local checks follow [`crate::loft::LoftSamplingPolicy`].
    /// This does not certify absence of distant surface intersections.
    Smooth,
}

/// One retained loft section with optional authored identity.
///
/// Source labels describe section occurrences, independently of shared profiles.
/// They do not change correspondence: loop and segment order still define it.
///
/// ```
/// use exedra_constructive::{builders, ir::{LoftSection, Placement3, RecipeBuilder}};
/// let mut builder = RecipeBuilder::new();
/// let profile = builder.add_profile(builders::circle(0.25)?);
/// let shoulder = builder.source_ref("vessel/shoulder");
/// let section = LoftSection::new(Placement3::translate(0.0, 0.0, 0.2), profile)
///     .with_source(shoulder);
/// assert_eq!(section.source, Some(shoulder));
/// # Ok::<(), exedra_constructive::profile::ProfileError>(())
/// ```
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LoftSection {
    /// Section placement relative to the loft's incoming construction frame.
    pub placement: Placement3,
    /// Profile supplying this section's boundary.
    pub profile: ProfileId,
    /// Optional opaque label interned with [`RecipeBuilder::source_ref`].
    pub source: Option<SourceId>,
}

impl LoftSection {
    /// Creates an unlabeled section.
    #[must_use]
    pub const fn new(placement: Placement3, profile: ProfileId) -> Self {
        Self {
            placement,
            profile,
            source: None,
        }
    }

    /// Binds an authored section label; recipe construction validates the id.
    #[must_use]
    pub const fn with_source(mut self, source: SourceId) -> Self {
        self.source = Some(source);
        self
    }
}

/// Shared mathematical sweep paths and framing intent.
pub use exedra_curves::path::{FramePolicy, Path3, PathClosure, PathJoin};

/// Section scale and twist along a sweep path.
pub use crate::section_law::{Law, SectionLaw, SectionLawError};

/// Parametric primitive specifications, evaluated via `exedra_primitives`.
#[derive(Copy, Clone, Debug, PartialEq)]
#[non_exhaustive]
pub enum PrimitiveSpec {
    /// An axis-aligned box with the given extents, minimum corner at the
    /// origin.
    Box {
        /// Extents along x, y, z; all positive.
        size: [f64; 3],
    },
    /// A capped cylinder along +Z, base center at the origin.
    Cylinder {
        /// Radius; positive.
        radius: f64,
        /// Height along +Z; positive.
        height: f64,
        /// Authored number of side segments; at least 3.
        ///
        /// Evaluation requires this not to exceed
        /// [`crate::discretize::DiscretizePolicy::max_segment_edges`], but
        /// does not derive it from chord tolerance. Callers requesting a
        /// tolerance-bounded round cylinder can calculate this value with
        /// [`crate::discretize::circular_edge_count`].
        segments: u32,
    },
}

/// CSG operation over two or more operands.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum CsgOp {
    /// Union of all operands.
    Union,
    /// First operand minus the union of the rest (the spec-database difference
    /// convention).
    Difference,
    /// Intersection of all operands.
    Intersection,
}

/// Signed half-space of an oriented plane retained by a recipe cut.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum PlaneSide {
    /// Points with `dot(normal, point) < distance`.
    Negative,
    /// Points with `dot(normal, point) > distance`.
    Positive,
}

/// One constructive node.
#[derive(Clone, Debug, PartialEq)]
#[non_exhaustive]
pub enum NodeKind {
    /// Authors the selected corner UV channel on every complete child body.
    ///
    /// Projection uses the child's evaluated coordinates before ancestor
    /// placement. Later placement carries UVs with the mesh. Existing mapping
    /// requires complete authored UV coverage. Source maps and materials survive.
    UvMap {
        /// Geometry to map, including imported meshes or groups.
        child: NodeId,
        /// Projection followed by a UV transform.
        mapping: UvMapping,
        /// Source/target channels and angular recovery policies.
        options: UvMappingOptions,
    },
    /// Places a child in an authored workplane resolved on one complete support
    /// body. The support is evaluated in this node's local coordinates and is
    /// not emitted by this node. Child-local XY lies on the resolved surface;
    /// +Z follows support winding. Ancestor transforms apply to both the frame
    /// and attached geometry afterward. Use a group or Boolean to include the
    /// support itself. Missing/ambiguous surfaces never reuse an older frame.
    OnWorkplane {
        /// Subtree that must produce exactly one completely evaluated body.
        support: NodeId,
        /// Subtree authored in workplane coordinates.
        child: NodeId,
        /// Persistent surface, projection line, and roll intent.
        attachment: crate::workplane::WorkplaneAttachment,
    },
    /// Capped cut in this node's input coordinates, after child transforms.
    /// Ancestor transforms place the completed cut; they do not move the plane
    /// relative to the child. Each completely evaluated closed child body is
    /// cut independently. A disjoint retained half emits no body.
    PlaneCut {
        /// Subtree supplying closed bodies.
        child: NodeId,
        /// Plane equation `dot(normal, point) = distance` in node-local units.
        plane: Plane3,
        /// Half-space retained, independent of outward cap winding.
        side: PlaneSide,
        /// Region and optional material override for generated caps.
        cap: crate::section::CutCap,
    },
    /// Closed extrusion along placement-local +Z ending at a plane.
    /// The target plane is in this node's coordinates, not profile coordinates.
    /// Ancestor transforms apply after the checked local operation. Accuracy
    /// and budgets come from [`crate::tessellate::EvalPolicy::section`].
    ExtrudeToPlane {
        /// Source profile, including holes.
        profile: ProfileId,
        /// Profile placement relative to the target plane's coordinate system.
        placement: Placement3,
        /// Forward target plane in this node's coordinates.
        plane: Plane3,
    },
    /// Fillet or chamfer selected edges of one evaluated child body.
    ///
    /// Finishing happens in child-local space before outer transforms or
    /// assembly placement. Unsupported targets produce an error diagnostic
    /// and no finished body. New faces inherit deterministic source ownership;
    /// see [`crate::edge_finish::finish_edges`] for material, normal and UV rules.
    EdgeFinish {
        /// Body to finish; groups producing several bodies are refused.
        child: NodeId,
        /// Stable region boundaries or all authored sharp edges.
        selection: EdgeSelection,
        /// Convex rounding profile and geometric tolerances.
        policy: RoundPolicy,
    },
    /// Extrude a profile from its local XY plane along local +Z.
    Extrude {
        /// The profile to extrude.
        profile: ProfileId,
        /// Placement of the profile's local frame in 3D.
        placement: Placement3,
        /// Extrusion distance along local +Z; positive and finite.
        height: f64,
        /// Which caps to close.
        caps: CapMode,
    },
    /// A blind pocket cut into a closed extrusion from one of its caps.
    ///
    /// `base` is a closed [`Self::Extrude`] or another pocket of one, and
    /// `profile`, a filled region without holes, is drawn in the base
    /// profile's coordinates. The pocket removes that region from the cap
    /// at `end` down to `depth`, which stays below the extrusion's height.
    /// Mesh evaluation subtracts the region's extrusion from the base; the
    /// native head cuts the same pocket exactly.
    Pocket {
        /// The pocketed extrusion.
        base: NodeId,
        /// The region removed, in the base profile's coordinates.
        profile: ProfileId,
        /// The cap the pocket opens on.
        end: ExtrusionEnd,
        /// Depth from that cap; positive and below the extrusion's height.
        depth: f64,
        /// Provenance tag of the pocket's floor and walls, in place of its
        /// profile's segment tags: native heads tag those faces with it.
        tag: Option<crate::profile::SegTag>,
    },
    /// Fillets or chamfers a closed extrusion's full-length edges where
    /// two profile segments tagged `tag` meet.
    ///
    /// `base` is a closed [`Self::Extrude`] or another axial finish of one,
    /// and pockets may be cut into the finished extrusion. The edges are
    /// treated as the profile's corners would be, by the shared profile
    /// corner treatment, so only corners between straight segments can be.
    /// Mesh evaluation extrudes the treated profile; the native head
    /// finishes the extrusion exactly.
    AxialFinish {
        /// The finished extrusion.
        base: NodeId,
        /// The tag both segments meeting at a finished corner carry.
        tag: crate::profile::SegTag,
        /// The treatment.
        finish: CornerFinish,
        /// Provenance tag of the faces the treatment makes; without one,
        /// they take `tag`.
        transition: Option<crate::profile::SegTag>,
    },
    /// A coaxial hole drilled into a closed body, in this node's coordinates
    /// after its base's transforms.
    ///
    /// The bore enters at `entry`, on the base's surface, and runs along
    /// `direction` into material in `steps`, each narrower and deeper than
    /// the one before, the last perhaps through the far side; between steps
    /// it leaves annular shoulders, and a last step that stops leaves a
    /// floor. A drill reaches its entry from outside, so the first step's
    /// cylinder continues back out of the base. Mesh evaluation subtracts
    /// the steps' cylinders; the native head cuts the bore exactly.
    Bore {
        /// The drilled body.
        base: NodeId,
        /// Where the bore enters the base.
        entry: [f64; 3],
        /// The bore's direction into material, of any length.
        direction: [f64; 3],
        /// Its parts, from the entry inward; at most [`MAX_BORE_STEPS`].
        steps: Vec<BoreStep>,
        /// Provenance tag of the faces the bore makes: native heads tag
        /// its walls, shoulders and floor with it.
        tag: Option<crate::profile::SegTag>,
        /// The least distance the bore must keep from the boundaries it
        /// does not cut, which native heads check in place of their
        /// policy's; mesh evaluation certifies no clearance.
        clearance: Option<f64>,
    },
    /// Circular passages cut through a closed body, in this node's
    /// coordinates after its base's transforms.
    ///
    /// Each passage removes the infinite cylinder about its axis, so it
    /// runs through the body wherever the cylinder meets it, and parallel
    /// passages may cross one another. Mesh evaluation subtracts cylinders
    /// reaching past the base; the native head cuts parallel passages
    /// exactly.
    Passages {
        /// The body cut.
        base: NodeId,
        /// Its passages; at least one and at most [`MAX_PASSAGES`].
        passages: Vec<Passage>,
        /// Provenance tag of the passages' walls: native heads tag them
        /// with it.
        tag: Option<crate::profile::SegTag>,
        /// The least distance the passages must keep from the boundaries
        /// they do not cut, which native heads check in place of their
        /// policy's; mesh evaluation certifies no clearance.
        clearance: Option<f64>,
    },
    /// Revolve a profile by right-handed positive rotation about local +Y:
    /// a quarter turn carries +X toward -Z, before applying placement.
    ///
    /// The profile lives in the local XY plane with profile x as radius
    /// and profile y as height along the axis, so the axis of revolution
    /// is the placement's Y axis (unlike [`PrimitiveSpec::Cylinder`], whose
    /// axis is Z). It may touch but must not cross the axis. A segment that lies on the axis is allowed only as the
    /// profile's final closing segment; evaluation emits no wall for it.
    Revolve {
        /// The profile to revolve; must lie at nonnegative radius.
        profile: ProfileId,
        /// Placement of the revolution frame in 3D.
        placement: Placement3,
        /// Sweep angle in radians, in `(0, 2*pi]`.
        sweep: f64,
        /// Which end caps to close for partial sweeps.
        caps: CapMode,
    },
    /// Loft between placed sections.
    ///
    /// Sections must share one segment structure: the same hole count and
    /// the same segment count per loop, so that segment `k` of every
    /// section corresponds. Corresponding segments are discretized with
    /// the largest edge count any section needs, so sections may differ
    /// freely in size and in which segments are curved. Sections with
    /// different structures are refused at evaluation with an
    /// `eval.loft.section_mismatch` diagnostic.
    /// Use [`crate::loft::correspond_profiles`] to prepare different line/arc
    /// structures with explicit seams and landmarks before adding profiles.
    Loft {
        /// Sections in order; at least two.
        sections: Vec<LoftSection>,
        /// Interpolation policy; correspondence is authored segment order.
        policy: LoftPolicy,
        /// Which end caps to close.
        caps: CapMode,
    },
    /// Sweep a profile along a path.
    Sweep {
        /// The swept profile.
        profile: ProfileId,
        /// The path to sweep along.
        path: Path3,
        /// Section scale and twist along the path;
        /// [`SectionLaw::IDENTITY`] keeps the section constant.
        section: SectionLaw,
        /// Which end caps to close.
        caps: CapMode,
    },
    /// A single-sided planar face (no thickness).
    PlanarFace {
        /// The face profile.
        profile: ProfileId,
        /// Placement of the profile plane in 3D.
        placement: Placement3,
    },
    /// A parametric primitive.
    Primitive {
        /// Primitive parameters.
        spec: PrimitiveSpec,
        /// Placement of the primitive's local frame.
        placement: Placement3,
    },
    /// Boolean combination of two or more child bodies.
    Csg {
        /// The operation.
        op: CsgOp,
        /// Operand nodes, in order; at least two.
        operands: Vec<NodeId>,
    },
    /// An affine transform of a child (rigid, scaled, or sheared;
    /// evaluation reports non-rigid transforms explicitly).
    Transform {
        /// The transformed child.
        child: NodeId,
        /// The transform matrix.
        xf: Placement3,
    },
    /// Mirror a child across a plane (winding is corrected at evaluation).
    Mirror {
        /// The mirrored child.
        child: NodeId,
        /// The mirror plane.
        plane: Plane3,
    },
    /// Instance of an earlier node's geometry under a placement.
    ///
    /// Instances never duplicate tessellation: evaluation reuses the
    /// definition's body and places a copy. A reflecting placement (for
    /// example a [`NodeKind::Mirror`] above the instance) reverses the
    /// copy's face loops so it stays outward.
    Instance {
        /// The instanced definition.
        of: NodeId,
        /// Instance placement.
        placement: Placement3,
    },
    /// A grouping of child nodes with no geometry of its own.
    Group {
        /// The grouped children.
        children: Vec<NodeId>,
    },
    /// An opaque imported mesh leaf under a placement.
    ///
    /// Imports participate in transforms, sanctioned [`Self::Mirror`] nodes,
    /// proper-placement instancing, CSG, and mesh-backed stretch. A reflection
    /// rebuilds face loops to retain outward orientation and preserves the
    /// built-in region, seam, sharpness, UV, and normal-override channels;
    /// internal provenance remains one imported feature.
    MeshImport {
        /// The imported mesh.
        import: ImportId,
        /// Placement of the mesh's local frame.
        placement: Placement3,
    },
    /// Inserts or removes a prismatic band without affinely scaling detail.
    ///
    /// Evaluation normalizes `plane`. Its negative half-space stays rigid;
    /// the positive half-space moves by `length` along the normalized normal.
    /// Positive length fills the resulting gap from the cut section. Negative
    /// length removes the slab from the plane to its positive offset by
    /// `-length`, then re-stitches only when the two sections match. Zero
    /// length leaves the child unchanged.
    ///
    /// The plane is expressed in this node's input coordinate space: after
    /// the child (including any inner stretch) has evaluated and before this
    /// deformation. Nested stretches therefore compose sequentially. See
    /// `docs/adr-0005-stretch-semantics.md`.
    Stretch {
        /// The stretched child.
        child: NodeId,
        /// The cutting plane.
        plane: Plane3,
        /// Signed insert/remove distance along the normalized plane normal.
        length: f64,
    },
    /// Displaces selected vertices without cutting or rebuilding triangle faces.
    ///
    /// Steps classify the same input positions in this node's local frame and
    /// accumulate their signed movements before output positions are stored.
    /// Exact plane-equation signs leave on-plane vertices stationary. Deformation
    /// precedes ancestor placement; nested nodes still act sequentially.
    /// Open triangle meshes are supported; active operations refuse polygon
    /// faces and collapsed triangles. All-zero steps leave the child unchanged.
    /// UVs and topology survive; faces with nonrigid stored movement lose normal
    /// overrides. Unchanged faces retain overrides even beside changed neighbors;
    /// full derived-normal extraction is available for consistent smoothing.
    /// Connectivity is part of this discrete operation's meaning: remeshing
    /// before displacement can change its result.
    StretchVertices {
        /// The child whose evaluated triangle meshes are displaced.
        child: NodeId,
        /// Nonempty, ordered displacements evaluated against unchanged input.
        steps: Vec<VertexStretchStep>,
    },
    /// A point-grid surface body: a row-major grid of 3D points
    /// tessellated as bilinear quad patches.
    ///
    /// With `thickness` the sheet becomes a closed solid: the given points
    /// form the front surface, a copy offset by `thickness` along averaged
    /// inward vertex normals forms the back, and open boundaries grow side
    /// walls. Without it the sheet is emitted open (boundary edges are
    /// mesh boundary).
    GridSurface {
        /// Row-major grid points; `rows * cols` entries.
        points: Vec<[f64; 3]>,
        /// Number of rows; at least 2 (3 when `close_u`).
        rows: u32,
        /// Number of columns; at least 2 (3 when `close_w`).
        cols: u32,
        /// Wrap rows: the last row of patches connects back to row 0.
        close_u: bool,
        /// Wrap columns: the last column of patches connects back to
        /// column 0.
        close_w: bool,
        /// Solid thickness (positive, finite), or `None` for an open sheet.
        thickness: Option<f64>,
        /// Placement of the grid's local frame in 3D.
        placement: Placement3,
    },
    /// A solid given by an implicit field, meshed under
    /// [`EvalPolicy::implicit`](crate::tessellate::EvalPolicy::implicit).
    ///
    /// Faces carry the regions of the field's
    /// [`Tagged`](exedra_implicit::Tagged) parts as face regions and
    /// [`Feature::ImplicitRegion`](crate::tessellate::Feature::ImplicitRegion)
    /// provenance; creases are kept sharp and marked so. The meshing report
    /// rides with the body, and an incomplete mesh is a warning. See
    /// [`crate::implicit`].
    Implicit {
        /// The field, in the leaf's local frame.
        field: exedra_implicit::Expr,
        /// The region meshed, in the local frame. `None` takes the box the
        /// field's claims bound its interior by, grown by two cells.
        bounds: Option<exedra_implicit::Aabb>,
        /// Placement of the local frame.
        placement: Placement3,
    },
}

/// One node: kind plus optional source, material and construction-chart bindings.
#[derive(Clone, Debug, PartialEq)]
pub struct Node {
    /// Opt-in rest coordinates for this generating operation; not inherited.
    pub surface_chart: Option<SurfaceChart>,
    /// What this node constructs.
    pub kind: NodeKind,
    /// Opaque frontend-assigned source reference.
    pub source: Option<SourceId>,
    /// Material slot binding, inherited by descendants that lack one.
    /// Resolve evaluated faces through [`crate::evaluate::PlacedBody::material_for_face`];
    /// Boolean surfaces can have different slots within one body, independently
    /// of geometric regions.
    pub material: Option<SlotId>,
    /// Opaque spec-issue citation: the node's specification is
    /// contradictory and the frontend chose a resolution. Evaluation
    /// reports the node as conflicted.
    pub issue: Option<SourceId>,
}

impl Node {
    /// An operation, such as a [`NodeKind`] or an [`crate::ops`] record, with
    /// no source, material, chart or issue binding.
    #[must_use]
    pub fn new(kind: impl Into<NodeKind>) -> Self {
        Self {
            surface_chart: None,
            kind: kind.into(),
            source: None,
            material: None,
            issue: None,
        }
    }

    /// Binds an opaque source reference interned with [`RecipeBuilder::source_ref`].
    #[must_use]
    pub const fn with_source(mut self, source: SourceId) -> Self {
        self.source = Some(source);
        self
    }

    /// Binds a material slot interned with [`RecipeBuilder::material_slot`].
    #[must_use]
    pub const fn with_material(mut self, slot: SlotId) -> Self {
        self.material = Some(slot);
        self
    }

    /// Authors construction UV coordinates for this generating operation.
    ///
    /// Extrusion, revolution, loft and sweep charts must match the node's
    /// operation; insertion refuses other pairings with
    /// [`RecipeError::SurfaceChart`]. Charts are not inherited through wrappers,
    /// and material values remain outside geometry.
    #[must_use]
    pub const fn with_surface_chart(mut self, chart: SurfaceChart) -> Self {
        self.surface_chart = Some(chart);
        self
    }

    /// Cites an opaque issue reference, interned in the source table, for a
    /// contradictory specification. Evaluation reports the node as conflicted
    /// instead of exact.
    #[must_use]
    pub const fn with_issue(mut self, issue: SourceId) -> Self {
        self.issue = Some(issue);
        self
    }
}

impl From<NodeKind> for Node {
    fn from(kind: NodeKind) -> Self {
        Self::new(kind)
    }
}

/// The most operands one CSG node accepts: Boolean provenance
/// ([`crate::tessellate::Feature::BooleanFace`]) addresses operands as
/// `u16`, and validation refuses larger lists rather than letting indices
/// saturate into one shared identity.
pub const MAX_CSG_OPERANDS: usize = u16::MAX as usize;

/// A frozen constructive recipe.
///
/// Immutable after [`RecipeBuilder::finish`]; all lookups are index-based
/// and deterministic.
#[derive(Clone, Debug)]
pub struct Recipe {
    profiles: Vec<Profile2>,
    nodes: Vec<Node>,
    root: NodeId,
    sources: Vec<String>,
    slots: Vec<String>,
    policies: Vec<String>,
    imports: Vec<exedra_mesh::Mesh>,
    fingerprints: Vec<Fingerprint>,
    ambiguous_sources: Vec<String>,
    recipe_fingerprint: Fingerprint,
}

impl Recipe {
    /// The root node.
    #[must_use]
    pub fn root(&self) -> NodeId {
        self.root
    }

    /// All nodes, children before parents.
    #[must_use]
    pub fn nodes(&self) -> &[Node] {
        &self.nodes
    }

    /// Looks up a node; `None` for out-of-range ids (hostile input never
    /// panics).
    #[must_use]
    pub fn node(&self, id: NodeId) -> Option<&Node> {
        self.nodes.get(id.0 as usize)
    }

    /// Returns the opaque source string bound to `node`.
    ///
    /// This direct recipe query follows the node's interned [`SourceId`]
    /// without exposing that two-step table traversal to callers. Emitted
    /// diagnostics already own the same resolved string so their report can
    /// travel without the recipe. Returns `None` when the node is unknown or
    /// has no source binding.
    ///
    /// # Example
    ///
    /// ```
    /// use exedra_constructive::ir::{
    ///     Node, NodeKind, Placement3, PrimitiveSpec, RecipeBuilder, RecipeError,
    /// };
    ///
    /// # fn main() -> Result<(), RecipeError> {
    /// let mut builder = RecipeBuilder::new();
    /// let source = builder.source_ref("panel/left");
    /// let panel = NodeKind::Primitive {
    ///     spec: PrimitiveSpec::Box {
    ///         size: [1.0, 2.0, 3.0],
    ///     },
    ///     placement: Placement3::IDENTITY,
    /// };
    /// let node = builder.add_node(Node::new(panel).with_source(source))?;
    /// let recipe = builder.finish(node)?;
    /// assert_eq!(recipe.source_of(node), Some("panel/left"));
    /// # Ok(())
    /// # }
    /// ```
    #[must_use]
    pub fn source_of(&self, node: NodeId) -> Option<&str> {
        let source = self.node(node)?.source?;
        self.source(source)
    }

    /// Whether more than one generating node carries `source`, so that no
    /// source-qualified selector can name one of them.
    #[must_use]
    pub fn source_is_ambiguous(&self, source: &str) -> bool {
        self.ambiguous_sources.iter().any(|label| label == source)
    }

    /// Looks up a profile; `None` for out-of-range ids.
    #[must_use]
    pub fn profile(&self, id: ProfileId) -> Option<&Profile2> {
        self.profiles.get(id.0 as usize)
    }

    /// All profiles.
    #[must_use]
    pub fn profiles(&self) -> &[Profile2] {
        &self.profiles
    }

    /// The interned source string behind a [`SourceId`]; `None` for
    /// out-of-range ids.
    #[must_use]
    pub fn source(&self, id: SourceId) -> Option<&str> {
        self.sources.get(id.0 as usize).map(String::as_str)
    }

    /// All interned source strings, in intern order.
    #[must_use]
    pub fn sources(&self) -> &[String] {
        &self.sources
    }

    /// All interned slot names, in intern order.
    #[must_use]
    pub fn slots(&self) -> &[String] {
        &self.slots
    }

    /// The interned policy string behind a [`PolicyId`]; `None` for
    /// out-of-range ids.
    #[must_use]
    pub fn policy(&self, id: PolicyId) -> Option<&str> {
        self.policies.get(id.0 as usize).map(String::as_str)
    }

    /// All interned curve-policy strings, in intern order.
    #[must_use]
    pub fn policies(&self) -> &[String] {
        &self.policies
    }

    /// Looks up an imported mesh; `None` for out-of-range ids.
    #[must_use]
    pub fn import(&self, id: ImportId) -> Option<&exedra_mesh::Mesh> {
        self.imports.get(id.0 as usize)
    }

    /// All imported meshes, in id order.
    #[must_use]
    pub fn imports(&self) -> &[exedra_mesh::Mesh] {
        &self.imports
    }

    /// The interned slot name behind a [`SlotId`]; `None` for out-of-range
    /// ids.
    #[must_use]
    pub fn slot(&self, id: SlotId) -> Option<&str> {
        self.slots.get(id.0 as usize).map(String::as_str)
    }

    /// A node's content fingerprint (children and schema version
    /// included); `None` for out-of-range ids.
    #[must_use]
    pub fn fingerprint(&self, id: NodeId) -> Option<Fingerprint> {
        self.fingerprints.get(id.0 as usize).copied()
    }

    /// Whole-recipe evaluation identity: root content plus reachable source-label
    /// ambiguity. Unlike a node fingerprint, this distinguishes shared definitions
    /// from independently authored identical definitions when naming semantics differ.
    /// Unreachable nodes do not affect this identity. Subtree geometry caches should
    /// continue to use [`Self::fingerprint`].
    #[must_use]
    pub fn recipe_fingerprint(&self) -> Fingerprint {
        self.recipe_fingerprint
    }

    pub(crate) fn ambiguous_sources(&self) -> &[String] {
        &self.ambiguous_sources
    }

    /// Freezes complete recipe tables in one checked step.
    ///
    /// Every rule of incremental construction applies: imports and nodes pass
    /// the same checks as [`RecipeBuilder::add_import`] and
    /// [`RecipeBuilder::add_node`], in table order, so a node can only reference
    /// earlier nodes. String tables keep their positions and must not repeat
    /// an entry. Recipes built from the same tables either way have the same
    /// identity.
    ///
    /// ```
    /// use exedra_constructive::builders;
    /// use exedra_constructive::ir::{
    ///     CapMode, Node, NodeId, NodeKind, Placement3, ProfileId, Recipe, RecipeParts, SlotId,
    ///     SourceId,
    /// };
    /// let recipe = Recipe::try_from_parts(RecipeParts {
    ///     profiles: vec![builders::rect_centered(0.6, 0.4)?],
    ///     sources: vec!["panel/body".into()],
    ///     slots: vec!["finish".into()],
    ///     policies: Vec::new(),
    ///     imports: Vec::new(),
    ///     nodes: vec![
    ///         Node::new(NodeKind::Extrude {
    ///             profile: ProfileId(0),
    ///             placement: Placement3::IDENTITY,
    ///             height: 0.02,
    ///             caps: CapMode::Both,
    ///         })
    ///         .with_source(SourceId(0))
    ///         .with_material(SlotId(0)),
    ///     ],
    ///     root: NodeId(0),
    /// })?;
    /// assert_eq!(recipe.source_of(NodeId(0)), Some("panel/body"));
    /// # Ok::<(), Box<dyn core::error::Error>>(())
    /// ```
    ///
    /// # Errors
    ///
    /// Returns the first refused item with its table, position and
    /// [`RecipeError`]. Counts are checked before any table is examined.
    pub fn try_from_parts(parts: RecipeParts) -> Result<Self, RecipePartsError> {
        let RecipeParts {
            profiles,
            sources,
            slots,
            policies,
            imports,
            nodes,
            root,
        } = parts;
        let refuse = |table, index, error| RecipePartsError {
            table,
            index,
            error,
        };
        let max = u32::MAX as usize;
        for (table, count) in [
            (RecipeTable::Profiles, profiles.len()),
            (RecipeTable::Sources, sources.len()),
            (RecipeTable::Slots, slots.len()),
            (RecipeTable::Policies, policies.len()),
            (RecipeTable::Imports, imports.len()),
            (RecipeTable::Nodes, nodes.len()),
        ] {
            if count > max {
                return Err(refuse(table, 0, RecipeError::TooManyEntries { count, max }));
            }
        }
        for (table, entries) in [
            (RecipeTable::Sources, &sources),
            (RecipeTable::Slots, &slots),
            (RecipeTable::Policies, &policies),
        ] {
            let mut seen = hashbrown::HashMap::with_capacity(entries.len());
            for (index, entry) in entries.iter().enumerate() {
                if let Some(first) = seen.insert(entry.as_str(), len_u32(index)) {
                    let error = RecipeError::DuplicateEntry { first };
                    return Err(refuse(table, index, error));
                }
            }
        }
        for (index, profile) in profiles.iter().enumerate() {
            check_profile_policies(profile, policies.len())
                .map_err(|error| refuse(RecipeTable::Profiles, index, error))?;
        }
        let mut builder = RecipeBuilder {
            profiles,
            nodes: Vec::with_capacity(nodes.len()),
            sources,
            slots,
            policies,
            imports: Vec::with_capacity(imports.len()),
        };
        for (index, mesh) in imports.into_iter().enumerate() {
            builder
                .add_import(mesh)
                .map_err(|error| refuse(RecipeTable::Imports, index, error))?;
        }
        for (index, node) in nodes.into_iter().enumerate() {
            builder
                .add_node(node)
                .map_err(|error| refuse(RecipeTable::Nodes, index, error))?;
        }
        builder
            .finish(root)
            .map_err(|error| refuse(RecipeTable::Root, 0, error))
    }

    /// Returns a new recipe mirrored across `plane` in recipe coordinates.
    ///
    /// Composition is structural: the complete frozen recipe is cloned and
    /// its existing root is wrapped in one [`NodeKind::Mirror`] node. Existing
    /// node and table ids therefore keep their meaning, including source,
    /// material, curve-policy, and imported-mesh references. The wrapper has
    /// no bindings of its own, so evaluated bodies remain attributed to their
    /// original producing nodes.
    ///
    /// This method does not evaluate or bake a mesh, and it does not encode a
    /// reflection in an [`NodeKind::Instance`] placement. The original recipe
    /// is unchanged.
    ///
    /// # Errors
    ///
    /// Returns [`RecipeError::InvalidParameter`] when the plane cannot be
    /// normalized into a finite reflection matrix.
    pub fn mirrored(&self, plane: Plane3) -> Result<Self, RecipeError> {
        let mut builder = RecipeBuilder::from_recipe(self);
        let root = builder.add_node(NodeKind::Mirror {
            child: self.root,
            plane,
        })?;
        builder.finish(root)
    }
}

/// Typed recipe-construction failure.
#[derive(Clone, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum RecipeError {
    /// An authored surface chart is invalid or does not match its node kind.
    SurfaceChart(ChartError),
    /// A referenced profile does not exist.
    UnknownProfile {
        /// The offending reference.
        profile: u32,
    },
    /// A referenced child node does not exist (children must be added
    /// before their parents).
    UnknownNode {
        /// The offending reference.
        node: u32,
    },
    /// A numeric parameter is non-finite or out of range.
    InvalidParameter {
        /// Which parameter, as a stable diagnostic name.
        what: &'static str,
    },
    /// A node needs more operands/children/sections than provided.
    TooFewOperands {
        /// Which node kind, as a stable diagnostic name.
        what: &'static str,
        /// How many were provided.
        count: usize,
    },
    /// A node has more operands than its provenance can address.
    TooManyOperands {
        /// Which node kind, as a stable diagnostic name.
        what: &'static str,
        /// How many were provided.
        count: usize,
        /// The most the node kind supports.
        max: usize,
    },
    /// The recipe has no nodes.
    Empty,
    /// A profile references a curve policy that was never registered.
    UnknownPolicy {
        /// The offending reference.
        policy: u32,
    },
    /// A source or issue binding references an uninterned string.
    UnknownSource {
        /// The offending reference.
        source: u32,
    },
    /// A material binding references an uninterned slot.
    UnknownSlot {
        /// The offending reference.
        slot: u32,
    },
    /// A referenced imported mesh does not exist.
    UnknownImport {
        /// The offending reference.
        import: u32,
    },
    /// An imported mesh is empty or fails validation.
    InvalidImport {
        /// Index the import would have received.
        import: u32,
    },
    /// An imported mesh carries an attribute layer the constructive head does
    /// not preserve or fingerprint; only the built-in layers in
    /// [`exedra_mesh::attr`] are supported.
    UnsupportedImportLayer {
        /// Index the import would have received.
        import: u32,
        /// The unsupported layer's stable name.
        name: &'static str,
    },
    /// A [`RecipeParts`] string table repeats an earlier entry. Positions are
    /// ids, so a repeated string would give one name two identities.
    DuplicateEntry {
        /// Position of the first occurrence.
        first: u32,
    },
    /// A [`RecipeParts`] table has more entries than `u32` ids can address.
    TooManyEntries {
        /// How many were provided.
        count: usize,
        /// The most a table can hold.
        max: usize,
    },
}

impl core::fmt::Display for RecipeError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::SurfaceChart(error) => error.fmt(f),
            Self::UnknownProfile { profile } => write!(f, "unknown profile id {profile}"),
            Self::UnknownNode { node } => write!(f, "unknown node id {node}"),
            Self::InvalidParameter { what } => write!(f, "invalid parameter: {what}"),
            Self::TooFewOperands { what, count } => {
                write!(f, "{what} needs more operands, got {count}")
            }
            Self::TooManyOperands { what, count, max } => {
                write!(f, "{what} allows at most {max} operands, got {count}")
            }
            Self::Empty => write!(f, "recipe has no nodes"),
            Self::UnknownPolicy { policy } => write!(f, "unknown curve policy id {policy}"),
            Self::UnknownSource { source } => write!(f, "unknown source id {source}"),
            Self::UnknownSlot { slot } => write!(f, "unknown slot id {slot}"),
            Self::UnknownImport { import } => write!(f, "unknown import id {import}"),
            Self::InvalidImport { import } => {
                write!(f, "import {import} is empty or fails validation")
            }
            Self::UnsupportedImportLayer { import, name } => {
                write!(
                    f,
                    "import {import} carries unsupported attribute layer {name}"
                )
            }
            Self::DuplicateEntry { first } => {
                write!(f, "table entry repeats the entry at position {first}")
            }
            Self::TooManyEntries { count, max } => {
                write!(
                    f,
                    "table has {count} entries, at most {max} are addressable"
                )
            }
        }
    }
}

impl core::error::Error for RecipeError {}

/// Complete recipe tables, frozen in one checked step by [`Recipe::try_from_parts`].
///
/// A spec compiler that emits a whole recipe at once can fill these tables
/// directly instead of driving a [`RecipeBuilder`]. Table positions are the ids
/// that nodes and profiles reference: `sources[i]` is `SourceId(i)`, `slots[i]`
/// is `SlotId(i)`, and likewise for profiles, policies, imports and nodes.
/// Nodes are listed children before parents.
#[derive(Clone, Debug)]
pub struct RecipeParts {
    /// Validated profiles; segments reference `policies` by position.
    pub profiles: Vec<Profile2>,
    /// Opaque source and issue references, each listed once.
    pub sources: Vec<String>,
    /// Material-slot names, each listed once.
    pub slots: Vec<String>,
    /// Opaque curve-policy references, each listed once.
    pub policies: Vec<String>,
    /// Externally produced meshes for [`NodeKind::MeshImport`] leaves.
    pub imports: Vec<exedra_mesh::Mesh>,
    /// Complete nodes, children before parents.
    pub nodes: Vec<Node>,
    /// The node the recipe evaluates.
    pub root: NodeId,
}

/// The [`RecipeParts`] table holding a refused item.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum RecipeTable {
    /// [`RecipeParts::profiles`].
    Profiles,
    /// [`RecipeParts::sources`].
    Sources,
    /// [`RecipeParts::slots`].
    Slots,
    /// [`RecipeParts::policies`].
    Policies,
    /// [`RecipeParts::imports`].
    Imports,
    /// [`RecipeParts::nodes`].
    Nodes,
    /// [`RecipeParts::root`].
    Root,
}

/// A [`RecipeParts`] item refused by [`Recipe::try_from_parts`].
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct RecipePartsError {
    /// Table holding the refused item.
    pub table: RecipeTable,
    /// Position of the item in its table; `0` for [`RecipeTable::Root`].
    pub index: usize,
    /// The validation failure, as incremental construction reports it.
    pub error: RecipeError,
}

impl core::fmt::Display for RecipePartsError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        let table = match self.table {
            RecipeTable::Profiles => "profiles",
            RecipeTable::Sources => "sources",
            RecipeTable::Slots => "slots",
            RecipeTable::Policies => "policies",
            RecipeTable::Imports => "imports",
            RecipeTable::Nodes => "nodes",
            RecipeTable::Root => return write!(f, "root: {}", self.error),
        };
        write!(f, "{table}[{}]: {}", self.index, self.error)
    }
}

impl core::error::Error for RecipePartsError {
    fn source(&self) -> Option<&(dyn core::error::Error + 'static)> {
        Some(&self.error)
    }
}

/// Append-only builder producing frozen [`Recipe`]s.
#[derive(Debug, Default)]
pub struct RecipeBuilder {
    profiles: Vec<Profile2>,
    nodes: Vec<Node>,
    sources: Vec<String>,
    slots: Vec<String>,
    policies: Vec<String>,
    imports: Vec<exedra_mesh::Mesh>,
}

impl RecipeBuilder {
    /// Creates an empty builder.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Reopens a frozen recipe only for the crate's structural composition
    /// helpers. Keeping this private avoids exposing a general mutation path
    /// whose id-remapping and table-merging contract would be much broader.
    fn from_recipe(recipe: &Recipe) -> Self {
        Self {
            profiles: recipe.profiles.clone(),
            nodes: recipe.nodes.clone(),
            sources: recipe.sources.clone(),
            slots: recipe.slots.clone(),
            policies: recipe.policies.clone(),
            imports: recipe.imports.clone(),
        }
    }

    /// Adds a validated profile.
    ///
    /// Any [`crate::profile::SegKind::PolicyTo`] segments must reference
    /// policies already registered through
    /// [`RecipeBuilder::curve_policy`].
    ///
    /// # Errors
    ///
    /// Fails when a segment references an unregistered policy.
    pub fn add_profile(&mut self, profile: Profile2) -> ProfileId {
        // Unregistered policies are caught at finish(); adding stays
        // infallible for builder ergonomics.
        self.profiles.push(profile);
        ProfileId(len_u32(self.profiles.len()) - 1)
    }

    /// Interns a source reference string.
    pub fn source_ref(&mut self, source: &str) -> SourceId {
        intern(&mut self.sources, source, SourceId)
    }

    /// Interns a material-slot name.
    pub fn material_slot(&mut self, name: &str) -> SlotId {
        intern(&mut self.slots, name, SlotId)
    }

    /// Registers (interns) a curve-policy reference for use in
    /// [`crate::profile::SegKind::PolicyTo`] segments. Register policies
    /// before adding profiles that reference them.
    pub fn curve_policy(&mut self, name: &str) -> PolicyId {
        intern(&mut self.policies, name, PolicyId)
    }

    /// Adds a local UV mapping with primary-channel, seam-continuity and face-average pole defaults.
    pub fn map_uv(&mut self, child: NodeId, mapping: UvMapping) -> Result<NodeId, RecipeError> {
        self.add_node(NodeKind::UvMap {
            child,
            mapping,
            options: UvMappingOptions::default(),
        })
    }

    /// Adds an externally produced mesh as an opaque import leaf.
    ///
    /// The frontend owns parsing (OFF/3DS/glTF live in its repository);
    /// this workspace accepts finished, valid meshes only.
    ///
    /// # Errors
    ///
    /// Fails when the mesh is empty or fails deep validation, or when it
    /// carries an attribute layer the constructive head does not know how to
    /// preserve or fingerprint (see [`RecipeError::UnsupportedImportLayer`]).
    pub fn add_import(&mut self, mesh: exedra_mesh::Mesh) -> Result<ImportId, RecipeError> {
        if mesh.faces().next().is_none() || !mesh.validate_deep().is_empty() {
            return Err(RecipeError::InvalidImport {
                import: len_u32(self.imports.len()),
            });
        }
        let uv1 = exedra_mesh::attr::CORNER_UV1;
        if mesh.attrs().layer_kind(uv1.domain(), uv1.name()).is_some()
            && mesh.attrs().sparse(uv1).is_none()
            && mesh.attrs().dense(uv1).is_none()
        {
            return Err(RecipeError::UnsupportedImportLayer {
                import: len_u32(self.imports.len()),
                name: uv1.name(),
            });
        }
        const BUILT_IN_LAYERS: &[(exedra_mesh::attributes::Domain, &str)] = &[
            (
                exedra_mesh::attr::VERTEX_POSITION.domain(),
                exedra_mesh::attr::VERTEX_POSITION.name(),
            ),
            (
                exedra_mesh::attr::VERTEX_SHARPNESS.domain(),
                exedra_mesh::attr::VERTEX_SHARPNESS.name(),
            ),
            (
                exedra_mesh::attr::CORNER_UV.domain(),
                exedra_mesh::attr::CORNER_UV.name(),
            ),
            (
                exedra_mesh::attr::CORNER_UV1.domain(),
                exedra_mesh::attr::CORNER_UV1.name(),
            ),
            (
                exedra_mesh::attr::CORNER_NORMAL_OVERRIDE.domain(),
                exedra_mesh::attr::CORNER_NORMAL_OVERRIDE.name(),
            ),
            (
                exedra_mesh::attr::EDGE_SEAM.domain(),
                exedra_mesh::attr::EDGE_SEAM.name(),
            ),
            (
                exedra_mesh::attr::EDGE_SHARPNESS.domain(),
                exedra_mesh::attr::EDGE_SHARPNESS.name(),
            ),
            (
                exedra_mesh::attr::FACE_REGION.domain(),
                exedra_mesh::attr::FACE_REGION.name(),
            ),
        ];
        for (domain, name) in mesh.attrs().keys() {
            if !BUILT_IN_LAYERS
                .iter()
                .any(|(built_domain, built_name)| *built_domain == domain && *built_name == name)
            {
                return Err(RecipeError::UnsupportedImportLayer {
                    import: len_u32(self.imports.len()),
                    name,
                });
            }
        }
        self.imports.push(mesh);
        Ok(ImportId(len_u32(self.imports.len()) - 1))
    }

    /// Adds a complete node after validating its operation and bindings.
    ///
    /// Parameters, child and table references, and the source, material,
    /// chart and issue bindings are checked against this builder before the
    /// node is appended, so a failed insertion leaves the builder unchanged.
    /// A plain [`NodeKind`] converts to an unbound [`Node`].
    ///
    /// ```
    /// use exedra_constructive::ir::{Node, NodeKind, Placement3, PrimitiveSpec, RecipeBuilder};
    /// let mut builder = RecipeBuilder::new();
    /// let source = builder.source_ref("panel/left");
    /// let finish = builder.material_slot("finish");
    /// let panel = NodeKind::Primitive {
    ///     spec: PrimitiveSpec::Box { size: [1.0, 2.0, 0.1] },
    ///     placement: Placement3::IDENTITY,
    /// };
    /// let node = builder.add_node(Node::new(panel).with_source(source).with_material(finish))?;
    /// assert_eq!(builder.finish(node)?.source_of(node), Some("panel/left"));
    /// # Ok::<(), exedra_constructive::ir::RecipeError>(())
    /// ```
    ///
    /// # Errors
    ///
    /// Returns the first typed [`RecipeError`] found.
    pub fn add_node(&mut self, node: impl Into<Node>) -> Result<NodeId, RecipeError> {
        let mut node = node.into();
        if let NodeKind::EdgeFinish { selection, .. } = &mut node.kind {
            selection.canonicalize();
        }
        self.validate_node(&node)?;
        // An identity-shaped law is stored as the canonical identity: every
        // encoding writes it as a constant sweep, so a round trip compares
        // equal to the recipe that was built.
        if let NodeKind::Sweep { section, .. } = &mut node.kind
            && section.is_identity()
        {
            *section = SectionLaw::IDENTITY;
        }
        self.nodes.push(node);
        Ok(NodeId(len_u32(self.nodes.len()) - 1))
    }

    /// Freezes the recipe with `root` as its result.
    ///
    /// # Errors
    ///
    /// Fails when the recipe is empty or `root` is out of range.
    pub fn finish(self, root: NodeId) -> Result<Recipe, RecipeError> {
        if self.nodes.is_empty() {
            return Err(RecipeError::Empty);
        }
        if root.0 as usize >= self.nodes.len() {
            return Err(RecipeError::UnknownNode { node: root.0 });
        }
        for profile in &self.profiles {
            check_profile_policies(profile, self.policies.len())?;
        }
        let fingerprints =
            compute_fingerprints(&self.profiles, &self.nodes, &self.sources, &self.imports);
        let ambiguous_sources = ambiguous_sources(&self.nodes, &self.sources, root);
        let mut recipe_fingerprint = fingerprints[root.0 as usize];
        if !ambiguous_sources.is_empty() {
            let mut bytes = Vec::from(&b"recipe-surface-ambiguity-v1"[..]);
            put_u128(&mut bytes, recipe_fingerprint.0);
            put_u32(&mut bytes, len_u32(ambiguous_sources.len()));
            for source in &ambiguous_sources {
                put_u32(&mut bytes, len_u32(source.len()));
                bytes.extend_from_slice(source.as_bytes());
            }
            recipe_fingerprint = Fingerprint(fnv128(&bytes, FNV128_OFFSET));
        }
        Ok(Recipe {
            ambiguous_sources,
            recipe_fingerprint,
            profiles: self.profiles,
            nodes: self.nodes,
            root,
            sources: self.sources,
            slots: self.slots,
            policies: self.policies,
            imports: self.imports,
            fingerprints,
        })
    }

    fn check_profile(&self, id: ProfileId) -> Result<(), RecipeError> {
        if (id.0 as usize) < self.profiles.len() {
            Ok(())
        } else {
            Err(RecipeError::UnknownProfile { profile: id.0 })
        }
    }

    fn check_node(&self, id: NodeId) -> Result<(), RecipeError> {
        if (id.0 as usize) < self.nodes.len() {
            Ok(())
        } else {
            Err(RecipeError::UnknownNode { node: id.0 })
        }
    }

    fn check_placement(&self, p: &Placement3) -> Result<(), RecipeError> {
        if p.is_finite() {
            Ok(())
        } else {
            Err(RecipeError::InvalidParameter { what: "placement" })
        }
    }

    fn check_plane(&self, plane: &Plane3) -> Result<(), RecipeError> {
        if plane.normalized().is_some() {
            Ok(())
        } else {
            Err(RecipeError::InvalidParameter { what: "plane" })
        }
    }

    fn validate_node(&self, node: &Node) -> Result<(), RecipeError> {
        let kind = &node.kind;
        self.validate_kind(kind)?;
        // Bindings must reference interned entries: hostile ids are typed
        // errors here, never a downstream index panic.
        for id in [node.source, node.issue].into_iter().flatten() {
            if id.0 as usize >= self.sources.len() {
                return Err(RecipeError::UnknownSource { source: id.0 });
            }
        }
        if let Some(slot) = node.material
            && slot.0 as usize >= self.slots.len()
        {
            return Err(RecipeError::UnknownSlot { slot: slot.0 });
        }
        if let Some(chart) = node.surface_chart {
            chart.validate().map_err(RecipeError::SurfaceChart)?;
            if !matches!(
                (kind, chart),
                (NodeKind::Extrude { .. }, SurfaceChart::Extrude { .. })
                    | (NodeKind::Revolve { .. }, SurfaceChart::Revolve { .. })
                    | (NodeKind::Loft { .. }, SurfaceChart::Loft { .. })
                    | (NodeKind::Sweep { .. }, SurfaceChart::Sweep { .. })
            ) {
                return Err(RecipeError::SurfaceChart(ChartError::WrongOperation));
            }
            if let (
                NodeKind::Loft { sections, .. },
                SurfaceChart::Loft {
                    reference_section, ..
                },
            ) = (kind, chart)
                && reference_section as usize >= sections.len()
            {
                return Err(RecipeError::SurfaceChart(
                    ChartError::InvalidReferenceSection {
                        section: reference_section,
                    },
                ));
            }
        }
        Ok(())
    }

    fn validate_kind(&self, kind: &NodeKind) -> Result<(), RecipeError> {
        match kind {
            NodeKind::OnWorkplane {
                support,
                child,
                attachment,
            } => {
                self.check_node(*support)?;
                self.check_node(*child)?;
                if !attachment.valid() {
                    return Err(RecipeError::InvalidParameter {
                        what: "workplane attachment",
                    });
                }
                Ok(())
            }
            NodeKind::PlaneCut {
                child, plane, cap, ..
            } => {
                self.check_node(*child)?;
                self.check_plane(plane)?;
                if let Some(slot) = cap.material
                    && slot.0 as usize >= self.slots.len()
                {
                    return Err(RecipeError::UnknownSlot { slot: slot.0 });
                }
                Ok(())
            }
            NodeKind::ExtrudeToPlane {
                profile,
                placement,
                plane,
            } => {
                self.check_profile(*profile)?;
                self.check_placement(placement)?;
                self.check_plane(plane)
            }
            NodeKind::Extrude {
                profile,
                placement,
                height,
                caps: _,
            } => {
                self.check_profile(*profile)?;
                self.check_placement(placement)?;
                if !(height.is_finite() && *height > 0.0) {
                    return Err(RecipeError::InvalidParameter { what: "height" });
                }
                Ok(())
            }
            NodeKind::Pocket {
                base,
                profile,
                end: _,
                depth,
                tag: _,
            } => {
                self.check_node(*base)?;
                self.check_profile(*profile)?;
                if !self.profiles[profile.0 as usize].holes().is_empty() {
                    return Err(RecipeError::InvalidParameter {
                        what: "pocket profile holes",
                    });
                }
                let Some((_, height)) = pocketed_extrusion(&self.nodes, *base) else {
                    return Err(RecipeError::InvalidParameter {
                        what: "pocket base",
                    });
                };
                if !(depth.is_finite() && *depth > 0.0 && *depth < height) {
                    return Err(RecipeError::InvalidParameter { what: "depth" });
                }
                Ok(())
            }
            NodeKind::AxialFinish {
                base,
                tag: _,
                finish,
                transition: _,
            } => {
                self.check_node(*base)?;
                if finished_extrusion(&self.nodes, *base).is_none() {
                    return Err(RecipeError::InvalidParameter {
                        what: "axial finish base",
                    });
                }
                let size = finish.size();
                if !(size.is_finite() && size > 0.0) {
                    return Err(RecipeError::InvalidParameter { what: "size" });
                }
                Ok(())
            }
            NodeKind::Bore {
                base,
                entry,
                direction,
                steps,
                tag: _,
                clearance,
            } => {
                self.check_node(*base)?;
                check_clearance(*clearance)?;
                if !entry.iter().all(|v| v.is_finite()) {
                    return Err(RecipeError::InvalidParameter { what: "entry" });
                }
                if exedra_math::normalize(*direction).is_none() {
                    return Err(RecipeError::InvalidParameter { what: "direction" });
                }
                if steps.is_empty() || steps.len() > MAX_BORE_STEPS {
                    return Err(RecipeError::InvalidParameter { what: "bore steps" });
                }
                let (mut radius, mut depth) = (f64::INFINITY, 0.0);
                for (index, step) in steps.iter().enumerate() {
                    if !(step.radius.is_finite() && step.radius > 0.0 && step.radius < radius) {
                        return Err(RecipeError::InvalidParameter { what: "radius" });
                    }
                    radius = step.radius;
                    match step.end {
                        BoreEnd::Depth(end) if end.is_finite() && end > depth => depth = end,
                        BoreEnd::Through if index + 1 == steps.len() => {}
                        _ => return Err(RecipeError::InvalidParameter { what: "depth" }),
                    }
                }
                Ok(())
            }
            NodeKind::Passages {
                base,
                passages,
                tag: _,
                clearance,
            } => {
                self.check_node(*base)?;
                check_clearance(*clearance)?;
                if passages.is_empty() || passages.len() > MAX_PASSAGES {
                    return Err(RecipeError::InvalidParameter { what: "passages" });
                }
                for passage in passages {
                    if !passage.point.iter().all(|v| v.is_finite()) {
                        return Err(RecipeError::InvalidParameter { what: "point" });
                    }
                    if exedra_math::normalize(passage.direction).is_none() {
                        return Err(RecipeError::InvalidParameter { what: "direction" });
                    }
                    if !(passage.radius.is_finite() && passage.radius > 0.0) {
                        return Err(RecipeError::InvalidParameter { what: "radius" });
                    }
                }
                Ok(())
            }
            NodeKind::Revolve {
                profile,
                placement,
                sweep,
                caps: _,
            } => {
                self.check_profile(*profile)?;
                self.check_placement(placement)?;
                if !(sweep.is_finite() && *sweep > 0.0 && *sweep <= core::f64::consts::TAU) {
                    return Err(RecipeError::InvalidParameter { what: "sweep" });
                }
                Ok(())
            }
            NodeKind::Loft {
                sections,
                policy: _,
                caps: _,
            } => {
                if sections.len() < 2 {
                    return Err(RecipeError::TooFewOperands {
                        what: "loft sections",
                        count: sections.len(),
                    });
                }
                for section in sections {
                    self.check_placement(&section.placement)?;
                    self.check_profile(section.profile)?;
                    if let Some(source) = section.source
                        && self.sources.get(source.0 as usize).is_none()
                    {
                        return Err(RecipeError::UnknownSource { source: source.0 });
                    }
                }
                Ok(())
            }
            NodeKind::Sweep {
                profile,
                path,
                section,
                caps,
            } => {
                self.check_profile(*profile)?;
                section
                    .validate()
                    .map_err(|_| RecipeError::InvalidParameter {
                        what: "sweep section law",
                    })?;
                let closed = matches!(
                    path,
                    Path3::MiteredPolyline {
                        closure: PathClosure::ClosedPlanar { .. },
                        ..
                    } | Path3::Curves {
                        closure: PathClosure::ClosedPlanar { .. },
                        ..
                    }
                );
                if closed && section.validate_closed().is_err() {
                    return Err(RecipeError::InvalidParameter {
                        what: "closed sweep section law seam",
                    });
                }
                if let Path3::Curves {
                    start,
                    segments,
                    section_x,
                    section_origin,
                    closure,
                    joins,
                } = path
                {
                    crate::path::validate_path_structure(*start, segments).map_err(|_| {
                        RecipeError::InvalidParameter {
                            what: "curve sweep path",
                        }
                    })?;
                    if section_x.iter().any(|v| !v.is_finite()) || *section_x == [0.0; 3] {
                        return Err(RecipeError::InvalidParameter {
                            what: "sweep section-X",
                        });
                    }
                    if section_origin.iter().any(|v| !v.is_finite()) {
                        return Err(RecipeError::InvalidParameter {
                            what: "sweep section origin",
                        });
                    }
                    if let PathJoin::Miter { limit } = joins
                        && (!limit.is_finite() || *limit < 1.0)
                    {
                        return Err(RecipeError::InvalidParameter {
                            what: "sweep miter limit",
                        });
                    }
                    if let PathClosure::ClosedPlanar { normal } = closure {
                        if normal.iter().any(|v| !v.is_finite()) || *normal == [0.0; 3] {
                            return Err(RecipeError::InvalidParameter {
                                what: "sweep plane normal",
                            });
                        }
                        if *caps != CapMode::None {
                            return Err(RecipeError::InvalidParameter {
                                what: "closed sweep caps",
                            });
                        }
                    }
                    return Ok(());
                }
                let points = path.polyline_points().expect("polyline variant");
                if points.len() < 2 {
                    return Err(RecipeError::TooFewOperands {
                        what: "sweep path points",
                        count: points.len(),
                    });
                }
                if points.iter().flatten().any(|v| !v.is_finite()) {
                    return Err(RecipeError::InvalidParameter { what: "sweep path" });
                }
                if points.windows(2).any(|w| w[0] == w[1]) {
                    return Err(RecipeError::InvalidParameter {
                        what: "sweep path duplicate point",
                    });
                }
                if let Path3::MiteredPolyline {
                    section_x,
                    section_origin,
                    closure,
                    miter_limit,
                    ..
                } = path
                {
                    if !miter_limit.is_finite() || *miter_limit < 1.0 {
                        return Err(RecipeError::InvalidParameter {
                            what: "sweep miter limit",
                        });
                    }
                    if section_x.iter().any(|v| !v.is_finite()) || *section_x == [0.0; 3] {
                        return Err(RecipeError::InvalidParameter {
                            what: "sweep section-X",
                        });
                    }
                    if section_origin.iter().any(|v| !v.is_finite()) {
                        return Err(RecipeError::InvalidParameter {
                            what: "sweep section origin",
                        });
                    }
                    if let PathClosure::ClosedPlanar { normal } = closure {
                        if points.len() < 3 {
                            return Err(RecipeError::TooFewOperands {
                                what: "closed sweep stations",
                                count: points.len(),
                            });
                        }
                        if normal.iter().any(|v| !v.is_finite()) || *normal == [0.0; 3] {
                            return Err(RecipeError::InvalidParameter {
                                what: "sweep plane normal",
                            });
                        }
                        if *caps != CapMode::None {
                            return Err(RecipeError::InvalidParameter {
                                what: "closed sweep caps",
                            });
                        }
                    }
                    if points.first() == points.last() {
                        return Err(RecipeError::InvalidParameter {
                            what: "sweep path repeated endpoint",
                        });
                    }
                }
                Ok(())
            }
            NodeKind::PlanarFace { profile, placement } => {
                self.check_profile(*profile)?;
                self.check_placement(placement)
            }
            NodeKind::Primitive { spec, placement } => {
                self.check_placement(placement)?;
                match spec {
                    PrimitiveSpec::Box { size } => {
                        if size.iter().all(|v| v.is_finite() && *v > 0.0) {
                            Ok(())
                        } else {
                            Err(RecipeError::InvalidParameter { what: "box size" })
                        }
                    }
                    PrimitiveSpec::Cylinder {
                        radius,
                        height,
                        segments,
                    } => {
                        let ok = radius.is_finite()
                            && *radius > 0.0
                            && height.is_finite()
                            && *height > 0.0
                            && *segments >= 3;
                        if ok {
                            Ok(())
                        } else {
                            Err(RecipeError::InvalidParameter { what: "cylinder" })
                        }
                    }
                }
            }
            NodeKind::EdgeFinish {
                child,
                selection,
                policy,
            } => {
                self.check_node(*child)?;
                if !selection.valid() {
                    return Err(RecipeError::InvalidParameter {
                        what: "edge finish selection",
                    });
                }
                policy
                    .validate()
                    .map_err(|_| RecipeError::InvalidParameter {
                        what: "edge finish policy",
                    })
            }
            NodeKind::Csg { op: _, operands } => {
                if operands.len() < 2 {
                    return Err(RecipeError::TooFewOperands {
                        what: "csg operands",
                        count: operands.len(),
                    });
                }
                // Boolean provenance addresses operands as `u16`.
                if operands.len() > MAX_CSG_OPERANDS {
                    return Err(RecipeError::TooManyOperands {
                        what: "csg operands",
                        count: operands.len(),
                        max: MAX_CSG_OPERANDS,
                    });
                }
                for operand in operands {
                    self.check_node(*operand)?;
                }
                Ok(())
            }
            NodeKind::Transform { child, xf } => {
                self.check_node(*child)?;
                self.check_placement(xf)
            }
            NodeKind::UvMap { child, mapping, .. } => {
                self.check_node(*child)?;
                mapping
                    .validate()
                    .map_err(|_| RecipeError::InvalidParameter { what: "uv mapping" })
            }
            NodeKind::Mirror { child, plane } => {
                self.check_node(*child)?;
                self.check_plane(plane)
            }
            NodeKind::Instance { of, placement } => {
                self.check_node(*of)?;
                self.check_placement(placement)
            }
            NodeKind::MeshImport { import, placement } => {
                if (import.0 as usize) >= self.imports.len() {
                    return Err(RecipeError::UnknownImport { import: import.0 });
                }
                self.check_placement(placement)
            }
            NodeKind::Implicit {
                field,
                bounds,
                placement,
            } => {
                self.check_placement(placement)?;
                let bounds_ok = match bounds {
                    // Fields are public, so the box may not be one.
                    Some(b) => exedra_implicit::Aabb::new(b.min, b.max).is_some(),
                    None => exedra_implicit::Formula::claims(field)
                        .support
                        .bounds()
                        .is_some(),
                };
                if !bounds_ok {
                    return Err(RecipeError::InvalidParameter {
                        what: "implicit bounds",
                    });
                }
                if crate::implicit::nesting(field) > crate::implicit::MAX_IMPLICIT_NESTING {
                    return Err(RecipeError::InvalidParameter {
                        what: "implicit nesting",
                    });
                }
                Ok(())
            }
            NodeKind::Group { children } => {
                if children.is_empty() {
                    return Err(RecipeError::TooFewOperands {
                        what: "group children",
                        count: 0,
                    });
                }
                for child in children {
                    self.check_node(*child)?;
                }
                Ok(())
            }
            NodeKind::StretchVertices { child, steps } => {
                self.check_node(*child)?;
                if steps.is_empty() {
                    return Err(RecipeError::TooFewOperands {
                        what: "vertex stretch steps",
                        count: 0,
                    });
                }
                if steps.len() > u32::MAX as usize {
                    return Err(RecipeError::TooManyOperands {
                        what: "vertex stretch steps",
                        count: steps.len(),
                        max: u32::MAX as usize,
                    });
                }
                for step in steps {
                    self.check_plane(&step.plane)?;
                    if !step.length.is_finite() {
                        return Err(RecipeError::InvalidParameter {
                            what: "vertex stretch length",
                        });
                    }
                }
                Ok(())
            }
            NodeKind::Stretch {
                child,
                plane,
                length,
            } => {
                self.check_node(*child)?;
                self.check_plane(plane)?;
                if length.is_finite() {
                    Ok(())
                } else {
                    Err(RecipeError::InvalidParameter {
                        what: "stretch length",
                    })
                }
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
                self.check_placement(placement)?;
                let min_rows = if *close_u { 3 } else { 2 };
                let min_cols = if *close_w { 3 } else { 2 };
                if *rows < min_rows || *cols < min_cols {
                    return Err(RecipeError::InvalidParameter { what: "grid size" });
                }
                let expected = (*rows as usize)
                    .checked_mul(*cols as usize)
                    .filter(|n| *n == points.len());
                if expected.is_none() {
                    return Err(RecipeError::InvalidParameter {
                        what: "grid point count",
                    });
                }
                if points.iter().any(|p| p.iter().any(|v| !v.is_finite())) {
                    return Err(RecipeError::InvalidParameter { what: "grid point" });
                }
                if let Some(t) = thickness
                    && !(t.is_finite() && *t > 0.0)
                {
                    return Err(RecipeError::InvalidParameter {
                        what: "grid thickness",
                    });
                }
                // Adjacent points must be distinct (including wraparound
                // pairs when a direction closes).
                let at = |r: u32, c: u32| points[(r * *cols + c) as usize];
                let row_pairs = if *close_u { *rows } else { *rows - 1 };
                let col_pairs = if *close_w { *cols } else { *cols - 1 };
                for r in 0..*rows {
                    for c in 0..col_pairs {
                        if at(r, c) == at(r, (c + 1) % *cols) {
                            return Err(RecipeError::InvalidParameter {
                                what: "grid duplicate adjacent point",
                            });
                        }
                    }
                }
                for c in 0..*cols {
                    for r in 0..row_pairs {
                        if at(r, c) == at((r + 1) % *rows, c) {
                            return Err(RecipeError::InvalidParameter {
                                what: "grid duplicate adjacent point",
                            });
                        }
                    }
                }
                Ok(())
            }
        }
    }
}

/// The closed extrusion a pocket chain from `base` cuts, through any axial
/// finishes of it, as its node and height, or `None` where the chain ends
/// anywhere else.
pub(crate) fn pocketed_extrusion(nodes: &[Node], mut base: NodeId) -> Option<(NodeId, f64)> {
    loop {
        match &nodes.get(base.0 as usize)?.kind {
            NodeKind::Pocket { base: next, .. } | NodeKind::AxialFinish { base: next, .. } => {
                base = *next;
            }
            NodeKind::Extrude {
                height,
                caps: CapMode::Both,
                ..
            } => return Some((base, *height)),
            _ => return None,
        }
    }
}

/// The closed extrusion an axial finish chain from `base` finishes, or
/// `None` where the chain ends anywhere else.
pub(crate) fn finished_extrusion(nodes: &[Node], mut base: NodeId) -> Option<NodeId> {
    loop {
        match &nodes.get(base.0 as usize)?.kind {
            NodeKind::AxialFinish { base: next, .. } => base = *next,
            NodeKind::Extrude {
                caps: CapMode::Both,
                ..
            } => return Some(base),
            _ => return None,
        }
    }
}

/// Checks that an authored clearance, if any, is positive and finite.
fn check_clearance(clearance: Option<f64>) -> Result<(), RecipeError> {
    match clearance {
        Some(value) if !(value.is_finite() && value > 0.0) => {
            Err(RecipeError::InvalidParameter { what: "clearance" })
        }
        _ => Ok(()),
    }
}

/// Checks that every policy-defined segment references a registered policy.
fn check_profile_policies(profile: &Profile2, policies: usize) -> Result<(), RecipeError> {
    for loop_ in core::iter::once(profile.outer()).chain(profile.holes().iter()) {
        for seg in loop_.segs() {
            if let crate::profile::SegKind::PolicyTo { policy, .. } = &seg.kind
                && policy.0 as usize >= policies
            {
                return Err(RecipeError::UnknownPolicy { policy: policy.0 });
            }
        }
    }
    Ok(())
}

fn intern<T>(table: &mut Vec<String>, value: &str, wrap: impl Fn(u32) -> T) -> T {
    if let Some(index) = table.iter().position(|s| s == value) {
        wrap(len_u32(index + 1) - 1)
    } else {
        table.push(String::from(value));
        wrap(len_u32(table.len()) - 1)
    }
}

// --- Fingerprints -----------------------------------------------------------

const FNV128_OFFSET: u128 = 0x6C62_272E_07BB_0142_62B8_2175_6295_C58D;
const FNV128_PRIME: u128 = 0x0000_0000_0100_0000_0000_0000_0000_013B;

fn fnv128(bytes: &[u8], seed: u128) -> u128 {
    let mut hash = seed;
    for &b in bytes {
        hash ^= u128::from(b);
        hash = hash.wrapping_mul(FNV128_PRIME);
    }
    hash
}

/// A face loop's half-edges rotated so the corner landing on the smallest
/// vertex index comes first — canonical under the arbitrary loop phase a
/// rebuild introduces.
pub(crate) fn canonical_face_loop_half_edges(
    mesh: &exedra_mesh::Mesh,
    face: exedra_mesh::FaceId,
) -> Vec<exedra_mesh::HalfEdgeId> {
    let mut loop_corners: Vec<(exedra_mesh::HalfEdgeId, u32)> = mesh
        .face_loop(face)
        .filter_map(|he| mesh.to_vertex(he).map(|v| (he, v.index())))
        .collect();
    if let Some(min_position) = loop_corners
        .iter()
        .enumerate()
        .min_by_key(|&(_, &(_, v))| v)
        .map(|(i, _)| i)
    {
        loop_corners.rotate_left(min_position);
    }
    loop_corners.into_iter().map(|(he, _)| he).collect()
}

/// A face loop's vertex indices rotated to start at the smallest index —
/// canonical under the arbitrary loop phase a rebuild introduces.
fn canonical_face_loop(mesh: &exedra_mesh::Mesh, face: exedra_mesh::FaceId) -> Vec<u32> {
    canonical_face_loop_half_edges(mesh, face)
        .into_iter()
        .filter_map(|he| mesh.to_vertex(he))
        .map(|v| v.index())
        .collect()
}

/// Crate-visible canonical loop helper for the serialization formats.
pub(crate) fn canonical_face_loop_pub(
    mesh: &exedra_mesh::Mesh,
    face: exedra_mesh::FaceId,
) -> Vec<u32> {
    canonical_face_loop(mesh, face)
}

/// Appends a presence byte (0/1) followed by the f32's bit pattern when
/// present.
fn put_present_f32(out: &mut Vec<u8>, value: Option<f32>) {
    match value {
        Some(v) => {
            out.push(1);
            out.extend_from_slice(&v.to_bits().to_le_bytes());
        }
        None => out.push(0),
    }
}

/// Appends a presence byte (0/1) followed by the bool as a single byte when
/// present.
fn put_present_bool(out: &mut Vec<u8>, value: Option<bool>) {
    match value {
        Some(v) => {
            out.push(1);
            out.push(u8::from(v));
        }
        None => out.push(0),
    }
}

/// Appends a presence byte (0/1) followed by each component's f32 bit
/// pattern when present.
fn put_present_floats(out: &mut Vec<u8>, value: Option<&[f32]>) {
    match value {
        Some(components) => {
            out.push(1);
            for &c in components {
                out.extend_from_slice(&c.to_bits().to_le_bytes());
            }
        }
        None => out.push(0),
    }
}

/// Canonical bytes of a mesh: every built-in attribute layer in
/// [`exedra_mesh::attr`], in deterministic iteration order.
///
/// Covers, in order: vertex positions, vertex sharpness overrides, face
/// loops (topology), face regions, and per-corner attributes (UV, normal
/// override, edge seam, edge sharpness) walked in the same rotated order as
/// [`canonical_face_loop`]. This must stay in sync with every attribute
/// layer [`RecipeBuilder::add_import`] accepts, since anything hashed here
/// is what keys the evaluation cache.
fn mesh_canon_bytes(mesh: &exedra_mesh::Mesh, out: &mut Vec<u8>) {
    let vertices: Vec<exedra_mesh::VertexId> = mesh.vertices().collect();
    put_u32(out, len_u32(vertices.len()));
    for vertex in &vertices {
        if let Some(p) = mesh.vertex_position(*vertex) {
            for &c in p {
                out.extend_from_slice(&c.to_bits().to_le_bytes());
            }
        }
    }
    for vertex in &vertices {
        put_present_f32(out, mesh.vertex_sharpness(*vertex));
    }

    let faces: Vec<exedra_mesh::FaceId> = mesh.faces().collect();
    put_u32(out, len_u32(faces.len()));
    for face in &faces {
        let loop_vertices = canonical_face_loop(mesh, *face);
        put_u32(out, len_u32(loop_vertices.len()));
        for index in loop_vertices {
            put_u32(out, index);
        }
    }
    for face in &faces {
        let region = mesh
            .attrs()
            .dense(exedra_mesh::attr::FACE_REGION)
            .and_then(|layer| layer.get((*face).into()))
            .copied()
            .unwrap_or(0);
        put_u32(out, region);
    }
    for face in &faces {
        for he in canonical_face_loop_half_edges(mesh, *face) {
            let uv = mesh
                .attrs()
                .sparse(exedra_mesh::attr::CORNER_UV)
                .and_then(|layer| layer.get(he.into()));
            put_present_floats(out, uv.map(|v| v.as_slice()));
            let normal = mesh
                .attrs()
                .sparse(exedra_mesh::attr::CORNER_NORMAL_OVERRIDE)
                .and_then(|layer| layer.get(he.into()));
            put_present_floats(out, normal.map(|v| v.as_slice()));
            put_present_bool(out, mesh.edge_seam(he));
            put_present_f32(out, mesh.edge_sharpness(he));
        }
    }
    if let Some(rule) = mesh.attrs().propagation(
        exedra_mesh::attr::CORNER_UV1.domain(),
        exedra_mesh::attr::CORNER_UV1.name(),
    ) {
        out.extend_from_slice(b"uv1");
        if let Some(layer) = mesh.attrs().dense(exedra_mesh::attr::CORNER_UV1) {
            out.push(1);
            for value in layer.default() {
                out.extend_from_slice(&value.to_bits().to_le_bytes());
            }
        } else {
            out.push(0);
        }
        out.push(match rule {
            exedra_mesh::attributes::Propagation::Unspecified => 0,
            exedra_mesh::attributes::Propagation::Clear => 1,
            exedra_mesh::attributes::Propagation::Copy => 2,
            exedra_mesh::attributes::Propagation::Interpolate => 3,
        });
        for face in mesh.faces() {
            for corner in canonical_face_loop_half_edges(mesh, face) {
                let uv = exedra_mesh_ops::uv::corner_uv(mesh, UvSet::Secondary, corner);
                put_present_floats(out, uv.as_ref().map(|v| v.as_slice()));
            }
        }
    }
}

fn ambiguous_sources(nodes: &[Node], sources: &[String], root: NodeId) -> Vec<String> {
    // Only reachable nodes affect whole-recipe evaluation identity. Count a
    // shared definition once, even when it has several occurrences.
    let mut reachable = alloc::vec![false; nodes.len()];
    reachable[root.0 as usize] = true;
    let mut counts = BTreeMap::new();
    for (index, node) in nodes.iter().enumerate().rev() {
        if !reachable[index] {
            continue;
        }
        if let Some(label) = node.source.map(|id| sources[id.0 as usize].as_str()) {
            *counts.entry(label).or_insert(0_u32) += 1;
        }
        let mut visit = |id: NodeId| reachable[id.0 as usize] = true;
        match &node.kind {
            NodeKind::OnWorkplane { support, child, .. } => {
                visit(*support);
                visit(*child);
            }
            NodeKind::PlaneCut { child, .. }
            | NodeKind::EdgeFinish { child, .. }
            | NodeKind::Transform { child, .. }
            | NodeKind::UvMap { child, .. }
            | NodeKind::Mirror { child, .. }
            | NodeKind::Stretch { child, .. }
            | NodeKind::StretchVertices { child, .. } => visit(*child),
            NodeKind::Instance { of, .. } => visit(*of),
            NodeKind::Pocket { base, .. }
            | NodeKind::AxialFinish { base, .. }
            | NodeKind::Bore { base, .. }
            | NodeKind::Passages { base, .. } => visit(*base),
            NodeKind::Group { children }
            | NodeKind::Csg {
                operands: children, ..
            } => {
                for &child in children {
                    visit(child);
                }
            }
            NodeKind::ExtrudeToPlane { .. }
            | NodeKind::Extrude { .. }
            | NodeKind::Revolve { .. }
            | NodeKind::Loft { .. }
            | NodeKind::Sweep { .. }
            | NodeKind::PlanarFace { .. }
            | NodeKind::Primitive { .. }
            | NodeKind::MeshImport { .. }
            | NodeKind::GridSurface { .. }
            | NodeKind::Implicit { .. } => {}
        }
    }
    counts
        .into_iter()
        .filter(|(_, count)| *count > 1)
        .map(|(label, _)| String::from(label))
        .collect()
}

fn compute_fingerprints(
    profiles: &[Profile2],
    nodes: &[Node],
    sources: &[String],
    imports: &[exedra_mesh::Mesh],
) -> Vec<Fingerprint> {
    // Profile hashes first (content-addressed, schema-stamped).
    let profile_hashes: Vec<u128> = profiles
        .iter()
        .map(|p| {
            let mut bytes = Vec::new();
            bytes.extend_from_slice(&crate::EVAL_SCHEMA_VERSION.to_le_bytes());
            p.canon_bytes(&mut bytes);
            fnv128(&bytes, FNV128_OFFSET)
        })
        .collect();

    let import_hashes: Vec<u128> = imports
        .iter()
        .map(|mesh| {
            let mut bytes = Vec::new();
            bytes.extend_from_slice(&crate::EVAL_SCHEMA_VERSION.to_le_bytes());
            mesh_canon_bytes(mesh, &mut bytes);
            fnv128(&bytes, FNV128_OFFSET)
        })
        .collect();

    let mut out: Vec<Fingerprint> = Vec::with_capacity(nodes.len());
    for node in nodes {
        let mut bytes = Vec::new();
        bytes.extend_from_slice(&crate::EVAL_SCHEMA_VERSION.to_le_bytes());
        node_canon_bytes(
            node,
            &profile_hashes,
            &import_hashes,
            &out,
            sources,
            &mut bytes,
        );
        out.push(Fingerprint(fnv128(&bytes, FNV128_OFFSET)));
    }
    out
}

fn put_f64(out: &mut Vec<u8>, v: f64) {
    out.extend_from_slice(&v.to_bits().to_le_bytes());
}

fn put_clearance(out: &mut Vec<u8>, clearance: Option<f64>) {
    match clearance {
        None => out.push(0),
        Some(value) => {
            out.push(1);
            put_f64(out, value);
        }
    }
}

fn put_tag(out: &mut Vec<u8>, tag: Option<crate::profile::SegTag>) {
    match tag {
        None => out.push(0),
        Some(crate::profile::SegTag(tag)) => {
            out.push(1);
            put_u32(out, tag);
        }
    }
}

fn put_u32(out: &mut Vec<u8>, v: u32) {
    out.extend_from_slice(&v.to_le_bytes());
}

fn put_u128(out: &mut Vec<u8>, v: u128) {
    out.extend_from_slice(&v.to_le_bytes());
}

fn put_placement(out: &mut Vec<u8>, p: &Placement3) {
    for row in &p.rows {
        for &v in row {
            put_f64(out, v);
        }
    }
}

fn put_plane(out: &mut Vec<u8>, plane: &Plane3) {
    for &v in &plane.normal {
        put_f64(out, v);
    }
    put_f64(out, plane.distance);
}

fn put_caps(out: &mut Vec<u8>, caps: CapMode) {
    out.push(match caps {
        CapMode::Both => 0,
        CapMode::Start => 1,
        CapMode::End => 2,
        CapMode::None => 3,
    });
}

/// Canonical bytes of one node, referencing children by fingerprint (so the
/// hash is a Merkle hash) and profiles by content hash.
fn node_canon_bytes(
    node: &Node,
    profile_hashes: &[u128],
    import_hashes: &[u128],
    node_fingerprints: &[Fingerprint],
    sources: &[String],
    out: &mut Vec<u8>,
) {
    let child = |out: &mut Vec<u8>, id: NodeId| {
        put_u128(out, node_fingerprints[id.0 as usize].0);
    };
    match &node.kind {
        NodeKind::OnWorkplane {
            support,
            child: c,
            attachment,
        } => {
            out.push(17);
            child(out, *support);
            child(out, *c);
            match &attachment.surface {
                crate::workplane::SurfaceSelector::SourceStartCap(source) => {
                    out.push(4);
                    put_u32(out, len_u32(source.len()));
                    out.extend_from_slice(source.as_bytes());
                }
                crate::workplane::SurfaceSelector::SourceEndCap(source) => {
                    out.push(5);
                    put_u32(out, len_u32(source.len()));
                    out.extend_from_slice(source.as_bytes());
                }
                crate::workplane::SurfaceSelector::SourceFloor(source) => {
                    out.push(6);
                    put_u32(out, len_u32(source.len()));
                    out.extend_from_slice(source.as_bytes());
                }
                crate::workplane::SurfaceSelector::StartCap => out.push(0),
                crate::workplane::SurfaceSelector::EndCap => out.push(1),
                crate::workplane::SurfaceSelector::Region(region) => {
                    out.push(2);
                    put_u32(out, *region);
                }
                crate::workplane::SurfaceSelector::OperandRegion(region) => {
                    out.push(3);
                    put_u32(out, u32::from(region.operand));
                    put_u32(out, region.region);
                }
            }
            for value in attachment
                .anchor
                .into_iter()
                .chain(attachment.projection)
                .chain(attachment.x_direction)
            {
                put_f64(out, value);
            }
        }
        NodeKind::PlaneCut {
            child: c,
            plane,
            side,
            cap,
        } => {
            out.push(15);
            child(out, *c);
            put_plane(out, plane);
            out.push(match side {
                PlaneSide::Negative => 0,
                PlaneSide::Positive => 1,
            });
            put_u32(out, cap.region);
            match cap.material {
                None => out.push(0),
                Some(slot) => {
                    out.push(1);
                    put_u32(out, slot.0);
                }
            }
            put_tag(out, cap.tag);
        }
        NodeKind::ExtrudeToPlane {
            profile,
            placement,
            plane,
        } => {
            out.push(16);
            put_u128(out, profile_hashes[profile.0 as usize]);
            put_placement(out, placement);
            put_plane(out, plane);
        }
        NodeKind::Extrude {
            profile,
            placement,
            height,
            caps,
        } => {
            out.push(0);
            put_u128(out, profile_hashes[profile.0 as usize]);
            put_placement(out, placement);
            put_f64(out, *height);
            put_caps(out, *caps);
        }
        NodeKind::Revolve {
            profile,
            placement,
            sweep,
            caps,
        } => {
            out.push(1);
            put_u128(out, profile_hashes[profile.0 as usize]);
            put_placement(out, placement);
            put_f64(out, *sweep);
            put_caps(out, *caps);
        }
        NodeKind::Loft {
            sections,
            policy,
            caps,
        } => {
            out.push(2);
            put_u32(out, len_u32(sections.len()));
            for section in sections {
                put_placement(out, &section.placement);
                put_u128(out, profile_hashes[section.profile.0 as usize]);
            }
            out.push(match policy {
                LoftPolicy::Ruled => 0,
                LoftPolicy::Smooth => 1,
            });
            put_caps(out, *caps);
            // Keep unlabeled loft identities unchanged. Labels are content,
            // never source-table indices, just like node provenance below.
            if sections.iter().any(|section| section.source.is_some()) {
                out.push(0xF0);
                for section in sections {
                    match section.source {
                        None => out.push(0),
                        Some(id) => {
                            out.push(1);
                            let label = sources[id.0 as usize].as_bytes();
                            put_u32(out, len_u32(label.len()));
                            out.extend_from_slice(label);
                        }
                    }
                }
            }
        }
        NodeKind::Sweep {
            profile,
            path,
            section,
            caps,
        } => {
            // A shaped sweep takes its own kind tag, so constant-section
            // sweeps keep their established fingerprints.
            let shaped = !section.is_identity();
            out.push(if shaped { 18 } else { 3 });
            put_u128(out, profile_hashes[profile.0 as usize]);
            match path {
                Path3::Polyline { points, frame } => {
                    out.push(0);
                    put_u32(out, len_u32(points.len()));
                    for p in points {
                        for &v in p {
                            put_f64(out, v);
                        }
                    }
                    out.push(match frame {
                        FramePolicy::RotationMinimizing => 0,
                    });
                }
                Path3::MiteredPolyline {
                    points,
                    section_x,
                    section_origin,
                    closure,
                    miter_limit,
                } => {
                    out.push(1);
                    put_u32(out, len_u32(points.len()));
                    for p in points {
                        for &v in p {
                            put_f64(out, v);
                        }
                    }
                    for &v in section_x {
                        put_f64(out, v);
                    }
                    put_f64(out, *miter_limit);
                    for &v in section_origin {
                        put_f64(out, v);
                    }
                    match closure {
                        PathClosure::Open => out.push(0),
                        PathClosure::ClosedPlanar { normal } => {
                            out.push(1);
                            for &v in normal {
                                put_f64(out, v);
                            }
                        }
                    }
                }
                Path3::Curves {
                    start,
                    segments,
                    section_x,
                    section_origin,
                    closure,
                    joins,
                } => {
                    out.push(2);
                    for &v in section_origin {
                        put_f64(out, v);
                    }
                    match closure {
                        PathClosure::Open => out.push(0),
                        PathClosure::ClosedPlanar { normal } => {
                            out.push(1);
                            for &v in normal {
                                put_f64(out, v);
                            }
                        }
                    }
                    match joins {
                        PathJoin::Smooth => out.push(0),
                        PathJoin::Miter { limit } => {
                            out.push(1);
                            put_f64(out, *limit);
                        }
                    }
                    for &v in start {
                        put_f64(out, v);
                    }
                    for &v in section_x {
                        put_f64(out, v);
                    }
                    put_u32(out, len_u32(segments.len()));
                    for segment in segments {
                        match segment {
                            crate::path::PathSegment3::Line { to } => {
                                out.push(0);
                                for &v in to {
                                    put_f64(out, v);
                                }
                            }
                            crate::path::PathSegment3::Arc {
                                axis_origin,
                                axis,
                                sweep,
                            } => {
                                out.push(1);
                                for &v in axis_origin.iter().chain(axis) {
                                    put_f64(out, v);
                                }
                                put_f64(out, *sweep);
                            }
                            crate::path::PathSegment3::Cubic {
                                control1,
                                control2,
                                to,
                            } => {
                                out.push(2);
                                for &v in control1.iter().chain(control2).chain(to) {
                                    put_f64(out, v);
                                }
                            }
                        }
                    }
                }
            }
            put_caps(out, *caps);
            if shaped {
                section.encode(out);
            }
        }
        NodeKind::PlanarFace { profile, placement } => {
            out.push(4);
            put_u128(out, profile_hashes[profile.0 as usize]);
            put_placement(out, placement);
        }
        NodeKind::Primitive { spec, placement } => {
            out.push(5);
            match spec {
                PrimitiveSpec::Box { size } => {
                    out.push(0);
                    for &v in size {
                        put_f64(out, v);
                    }
                }
                PrimitiveSpec::Cylinder {
                    radius,
                    height,
                    segments,
                } => {
                    out.push(1);
                    put_f64(out, *radius);
                    put_f64(out, *height);
                    put_u32(out, *segments);
                }
            }
            put_placement(out, placement);
        }
        NodeKind::EdgeFinish {
            child: c,
            selection,
            policy,
        } => {
            out.push(14);
            child(out, *c);
            match selection {
                EdgeSelection::SharpEdges => out.push(0),
                EdgeSelection::RegionBoundaries(pairs) => {
                    out.push(1);
                    put_u32(out, len_u32(pairs.len()));
                    for pair in pairs {
                        for &region in pair {
                            put_u32(out, region);
                        }
                    }
                }
                EdgeSelection::OperandBoundaries(pairs) => {
                    out.push(2);
                    put_u32(out, len_u32(pairs.len()));
                    for pair in pairs {
                        for source in pair {
                            out.extend_from_slice(&source.operand.to_le_bytes());
                            put_u32(out, source.region);
                        }
                    }
                }
            }
            match policy.kind {
                RoundKind::Fillet { radius } => {
                    out.push(0);
                    put_f64(out, radius);
                }
                RoundKind::Chamfer { setback } => {
                    out.push(1);
                    put_f64(out, setback);
                }
            }
            out.push(u8::from(policy.segments.is_some()));
            if let Some(n) = policy.segments {
                put_u32(out, n);
            }
            put_f64(out, policy.chord_tolerance);
            out.extend_from_slice(&policy.sharpness_threshold.to_bits().to_le_bytes());
            out.push(u8::from(policy.region.is_some()));
            if let Some(region) = policy.region {
                put_u32(out, region);
            }
            put_f64(out, policy.max_planar_deviation);
            put_f64(out, policy.max_tangent_turn);
        }
        NodeKind::Csg { op, operands } => {
            out.push(6);
            out.push(match op {
                CsgOp::Union => 0,
                CsgOp::Difference => 1,
                CsgOp::Intersection => 2,
            });
            put_u32(out, len_u32(operands.len()));
            for operand in operands {
                child(out, *operand);
            }
        }
        NodeKind::Transform { child: c, xf } => {
            out.push(7);
            child(out, *c);
            put_placement(out, xf);
        }
        NodeKind::UvMap {
            child: c,
            mapping,
            options,
        } => {
            out.push(19);
            child(out, *c);
            out.extend_from_slice(&[
                u8::from(options.source == UvSet::Secondary),
                u8::from(options.target == UvSet::Secondary),
                u8::from(options.seams == UvSeamPolicy::Continuous),
                u8::from(options.poles == UvPolePolicy::FaceAverage),
            ]);
            match mapping.projection {
                UvProjection::Face => out.push(3),
                UvProjection::Cylindrical(frame)
                | UvProjection::Spherical(frame)
                | UvProjection::Toroidal { frame, .. } => {
                    out.push(match mapping.projection {
                        UvProjection::Cylindrical(_) => 4,
                        UvProjection::Spherical(_) => 5,
                        _ => 6,
                    });
                    for value in frame.origin.into_iter().chain(frame.u).chain(frame.v) {
                        put_f64(out, value);
                    }
                    if let UvProjection::Toroidal { major_radius, .. } = mapping.projection {
                        put_f64(out, major_radius);
                    }
                }
                UvProjection::Perspective(projector) => {
                    out.push(7);
                    for value in projector
                        .frame
                        .origin
                        .into_iter()
                        .chain(projector.frame.u)
                        .chain(projector.frame.v)
                        .chain(projector.focal)
                        .chain([projector.near])
                    {
                        put_f64(out, value);
                    }
                }
                UvProjection::Existing => out.push(0),
                UvProjection::Planar(frame) => {
                    out.push(1);
                    for value in frame.origin.into_iter().chain(frame.u).chain(frame.v) {
                        put_f64(out, value);
                    }
                }
                UvProjection::Box(layout) => {
                    out.push(2);
                    for value in layout
                        .swap_axes
                        .into_iter()
                        .chain(layout.flip_u)
                        .chain(layout.flip_v)
                    {
                        out.push(u8::from(value));
                    }
                }
            }
            for value in mapping
                .transform
                .matrix
                .into_iter()
                .flatten()
                .chain(mapping.transform.offset)
            {
                put_f64(out, value);
            }
        }
        NodeKind::Mirror { child: c, plane } => {
            out.push(8);
            child(out, *c);
            put_plane(out, plane);
        }
        NodeKind::Instance { of, placement } => {
            out.push(9);
            child(out, *of);
            put_placement(out, placement);
        }
        NodeKind::Group { children } => {
            out.push(10);
            put_u32(out, len_u32(children.len()));
            for c in children {
                child(out, *c);
            }
        }
        NodeKind::MeshImport { import, placement } => {
            out.push(12);
            put_u128(out, import_hashes[import.0 as usize]);
            put_placement(out, placement);
        }
        NodeKind::Pocket {
            base,
            profile,
            end,
            depth,
            tag,
        } => {
            out.push(21);
            child(out, *base);
            put_u128(out, profile_hashes[profile.0 as usize]);
            out.push(match end {
                ExtrusionEnd::Start => 0,
                ExtrusionEnd::End => 1,
            });
            put_f64(out, *depth);
            put_tag(out, *tag);
        }
        NodeKind::AxialFinish {
            base,
            tag,
            finish,
            transition,
        } => {
            out.push(24);
            child(out, *base);
            put_u32(out, tag.0);
            out.push(match finish {
                CornerFinish::Fillet { .. } => 0,
                CornerFinish::Chamfer { .. } => 1,
            });
            put_f64(out, finish.size());
            put_tag(out, *transition);
        }
        NodeKind::Bore {
            base,
            entry,
            direction,
            steps,
            tag,
            clearance,
        } => {
            out.push(22);
            child(out, *base);
            for value in entry.iter().chain(direction) {
                put_f64(out, *value);
            }
            put_u32(out, len_u32(steps.len()));
            for step in steps {
                put_f64(out, step.radius);
                match step.end {
                    BoreEnd::Depth(depth) => {
                        out.push(0);
                        put_f64(out, depth);
                    }
                    BoreEnd::Through => out.push(1),
                }
            }
            put_tag(out, *tag);
            put_clearance(out, *clearance);
        }
        NodeKind::Passages {
            base,
            passages,
            tag,
            clearance,
        } => {
            out.push(23);
            child(out, *base);
            put_u32(out, len_u32(passages.len()));
            for passage in passages {
                for value in passage.point.iter().chain(&passage.direction) {
                    put_f64(out, *value);
                }
                put_f64(out, passage.radius);
            }
            put_tag(out, *tag);
            put_clearance(out, *clearance);
        }
        NodeKind::Implicit {
            field,
            bounds,
            placement,
        } => {
            out.push(20);
            crate::implicit::encode(out, field, *bounds);
            put_placement(out, placement);
        }
        NodeKind::StretchVertices { child: c, steps } => {
            out.push(18);
            // Local evaluation and exact plane ownership revision.
            out.push(1);
            child(out, *c);
            put_u32(out, len_u32(steps.len()));
            for step in steps {
                put_plane(out, &step.plane);
                put_f64(out, step.length);
            }
        }
        NodeKind::Stretch {
            child: c,
            plane,
            length,
        } => {
            out.push(11);
            child(out, *c);
            put_plane(out, plane);
            put_f64(out, *length);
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
            out.push(13);
            put_u32(out, *rows);
            put_u32(out, *cols);
            out.push(u8::from(*close_u));
            out.push(u8::from(*close_w));
            match thickness {
                Some(t) => {
                    out.push(1);
                    put_f64(out, *t);
                }
                None => out.push(0),
            }
            for p in points {
                for &v in p {
                    put_f64(out, v);
                }
            }
            put_placement(out, placement);
        }
    }
    match node.surface_chart {
        None => out.push(0),
        Some(chart) => {
            match chart {
                SurfaceChart::Extrude { .. } => out.push(1),
                SurfaceChart::Loft {
                    reference_section,
                    rest_length,
                    stations,
                    ..
                } => {
                    // Distance-placed stations take their own tag, so
                    // index-placed charts keep their fingerprints.
                    out.push(match stations {
                        crate::chart::LoftStations::SectionIndex => 3,
                        crate::chart::LoftStations::DatumDistance => 5,
                    });
                    out.extend_from_slice(&reference_section.to_le_bytes());
                    put_f64(out, rest_length);
                }
                SurfaceChart::Sweep { .. } => out.push(4),
                SurfaceChart::Revolve {
                    reference_radius, ..
                } => {
                    out.push(2);
                    put_f64(out, reference_radius);
                }
            }
            for transform in [chart.wall(), chart.caps()] {
                for v in transform
                    .matrix
                    .into_iter()
                    .flatten()
                    .chain(transform.offset)
                {
                    put_f64(out, v);
                }
            }
        }
    }
    // Source references participate in identity: two structurally equal
    // nodes with different source labels are different provenance-wise but
    // evaluate identically, so sources are hashed into a separate trailing
    // section rather than mixed into geometry bytes. (Kept in the same
    // fingerprint: caches key on geometry + provenance to keep source maps
    // reusable verbatim.)
    match node.source {
        None => out.push(0),
        Some(id) => {
            out.push(1);
            let s = sources[id.0 as usize].as_bytes();
            put_u32(out, len_u32(s.len()));
            out.extend_from_slice(s);
        }
    }
    match node.material {
        None => out.push(0),
        Some(SlotId(slot)) => {
            out.push(1);
            put_u32(out, slot);
        }
    }
    match node.issue {
        None => out.push(0),
        Some(id) => {
            out.push(1);
            let s = sources[id.0 as usize].as_bytes();
            put_u32(out, len_u32(s.len()));
            out.extend_from_slice(s);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::builders;
    use alloc::vec;

    fn simple_recipe(height: f64) -> Recipe {
        let mut b = RecipeBuilder::new();
        let profile = b.add_profile(builders::rect_from_corner(2.0, 1.0).expect("rect"));
        let src = b.source_ref("test:panel");
        let node = b
            .add_node(
                Node::new(NodeKind::Extrude {
                    profile,
                    placement: Placement3::IDENTITY,
                    height,
                    caps: CapMode::Both,
                })
                .with_source(src),
            )
            .expect("valid extrude");
        b.finish(node).expect("valid recipe")
    }

    #[test]
    fn builder_validates_references_and_parameters() {
        let mut b = RecipeBuilder::new();
        assert_eq!(
            b.add_node(NodeKind::Extrude {
                profile: ProfileId(0),
                placement: Placement3::IDENTITY,
                height: 1.0,
                caps: CapMode::Both,
            }),
            Err(RecipeError::UnknownProfile { profile: 0 })
        );
        let profile = b.add_profile(builders::rect_from_corner(1.0, 1.0).expect("rect"));
        assert_eq!(
            b.add_node(NodeKind::Extrude {
                profile,
                placement: Placement3::IDENTITY,
                height: -1.0,
                caps: CapMode::Both,
            }),
            Err(RecipeError::InvalidParameter { what: "height" })
        );
        assert_eq!(
            b.add_node(NodeKind::Csg {
                op: CsgOp::Union,
                operands: vec![NodeId(5), NodeId(6)],
            }),
            Err(RecipeError::UnknownNode { node: 5 })
        );
        // Forward references are impossible: children must already exist.
        let node = b
            .add_node(NodeKind::Extrude {
                profile,
                placement: Placement3::IDENTITY,
                height: 1.0,
                caps: CapMode::Both,
            })
            .expect("valid");
        assert_eq!(
            b.add_node(NodeKind::Instance {
                of: NodeId(node.0 + 1),
                placement: Placement3::IDENTITY,
            }),
            Err(RecipeError::UnknownNode { node: 1 })
        );
    }

    #[test]
    fn failed_insertions_leave_no_node_or_binding_behind() {
        let extrude = |profile, height| NodeKind::Extrude {
            profile,
            placement: Placement3::IDENTITY,
            height,
            caps: CapMode::Both,
        };
        let build = |failures: bool| {
            let mut b = RecipeBuilder::new();
            let profile = b.add_profile(builders::rect_from_corner(2.0, 1.0).expect("rect"));
            let source = b.source_ref("test:panel");
            let slot = b.material_slot("finish");
            if failures {
                // Invalid geometry with valid bindings, then valid geometry
                // with each kind of invalid binding.
                let bound = |kind| Node::new(kind).with_source(source).with_material(slot);
                assert_eq!(
                    b.add_node(bound(extrude(profile, -1.0))),
                    Err(RecipeError::InvalidParameter { what: "height" })
                );
                for (node, error) in [
                    (
                        Node::new(extrude(profile, 1.0)).with_source(SourceId(9)),
                        RecipeError::UnknownSource { source: 9 },
                    ),
                    (
                        Node::new(extrude(profile, 1.0)).with_material(SlotId(9)),
                        RecipeError::UnknownSlot { slot: 9 },
                    ),
                    (
                        Node::new(extrude(profile, 1.0)).with_issue(SourceId(9)),
                        RecipeError::UnknownSource { source: 9 },
                    ),
                    (
                        Node::new(NodeKind::Primitive {
                            spec: PrimitiveSpec::Box { size: [1.0; 3] },
                            placement: Placement3::IDENTITY,
                        })
                        .with_surface_chart(SurfaceChart::Extrude {
                            wall: crate::chart::ChartTransform::IDENTITY,
                            caps: crate::chart::ChartTransform::IDENTITY,
                        }),
                        RecipeError::SurfaceChart(ChartError::WrongOperation),
                    ),
                ] {
                    assert_eq!(b.add_node(node), Err(error));
                }
                assert!(b.nodes.is_empty());
            }
            let first = b.add_node(extrude(profile, 1.0)).expect("unbound retry");
            let second = b
                .add_node(Node::new(extrude(profile, 2.0)).with_source(source))
                .expect("bound retry");
            assert_eq!((first, second), (NodeId(0), NodeId(1)));
            let root = b
                .add_node(NodeKind::Group {
                    children: vec![first, second],
                })
                .expect("group");
            b.finish(root).expect("recipe")
        };
        let retried = build(true);
        assert_eq!(retried.node(NodeId(0)).unwrap().source, None);
        assert_eq!(retried.node(NodeId(0)).unwrap().material, None);
        assert_eq!(
            retried.recipe_fingerprint(),
            build(false).recipe_fingerprint()
        );
    }

    fn parts_of(recipe: &Recipe) -> RecipeParts {
        RecipeParts {
            profiles: recipe.profiles().to_vec(),
            sources: recipe.sources().to_vec(),
            slots: recipe.slots().to_vec(),
            policies: recipe.policies().to_vec(),
            imports: recipe.imports().to_vec(),
            nodes: recipe.nodes().to_vec(),
            root: recipe.root(),
        }
    }

    fn unit_box() -> NodeKind {
        NodeKind::Primitive {
            spec: PrimitiveSpec::Box { size: [1.0; 3] },
            placement: Placement3::IDENTITY,
        }
    }

    #[test]
    fn parts_freeze_to_the_incrementally_built_identity() {
        use crate::chart::ChartTransform;
        use crate::profile::{Loop2, Seg2, SegKind};
        let mut b = RecipeBuilder::new();
        let policy = b.curve_policy("test.transition@1");
        let outer = Loop2::new(vec![
            Seg2::line((1.0, 0.0)),
            Seg2::policy((1.0, 1.0), policy, SegKind::Line),
            Seg2::line((0.0, 1.0)),
            Seg2::line((0.0, 0.0)),
        ])
        .unwrap();
        let curved = b.add_profile(Profile2::simple(outer).unwrap());
        let circle = b.add_profile(builders::circle(0.5).unwrap());
        let issue = b.source_ref("test.issue");
        let station = b.source_ref("test.station");
        let slot = b.material_slot("finish");
        let extrude = NodeKind::Extrude {
            profile: curved,
            placement: Placement3::IDENTITY,
            height: 1.0,
            caps: CapMode::Both,
        };
        let chart = SurfaceChart::Extrude {
            wall: ChartTransform::IDENTITY,
            caps: ChartTransform::IDENTITY,
        };
        let extrude = b
            .add_node(
                Node::new(extrude)
                    .with_issue(issue)
                    .with_material(slot)
                    .with_surface_chart(chart),
            )
            .unwrap();
        let loft = b
            .add_node(NodeKind::Loft {
                sections: vec![
                    LoftSection::new(Placement3::IDENTITY, circle).with_source(station),
                    LoftSection::new(Placement3::translate(0.0, 0.0, 1.0), circle),
                ],
                policy: LoftPolicy::Ruled,
                caps: CapMode::Both,
            })
            .unwrap();
        let root = b
            .add_node(NodeKind::Group {
                children: vec![extrude, loft],
            })
            .unwrap();
        for recipe in [
            b.finish(root).unwrap(),
            crate::text::tests_support::full_coverage_recipe(),
        ] {
            let frozen = Recipe::try_from_parts(parts_of(&recipe)).unwrap();
            assert_eq!(frozen.recipe_fingerprint(), recipe.recipe_fingerprint());
            assert_eq!(frozen.nodes(), recipe.nodes());
            for id in (0..recipe.nodes().len()).map(|i| NodeId(len_u32(i))) {
                assert_eq!(frozen.fingerprint(id), recipe.fingerprint(id));
            }
        }
    }

    #[test]
    fn parts_keep_table_positions_and_refuse_repeated_names() {
        let parts = |sources: &[&str], slots: &[&str]| RecipeParts {
            profiles: Vec::new(),
            sources: sources.iter().map(|s| String::from(*s)).collect(),
            slots: slots.iter().map(|s| String::from(*s)).collect(),
            policies: Vec::new(),
            imports: Vec::new(),
            nodes: vec![Node::new(unit_box()).with_source(SourceId(0))],
            root: NodeId(0),
        };
        // Interning would have reordered nothing here, but it would have
        // merged the repeat below and shifted every later id.
        let recipe = Recipe::try_from_parts(parts(&["b", "a"], &[])).unwrap();
        assert_eq!(recipe.source_of(NodeId(0)), Some("b"));
        for (sources, slots, table) in [
            (&["a", "b", "a"][..], &[][..], RecipeTable::Sources),
            (&["a"][..], &["x", "y", "x"][..], RecipeTable::Slots),
        ] {
            assert_eq!(
                Recipe::try_from_parts(parts(sources, slots)).unwrap_err(),
                RecipePartsError {
                    table,
                    index: 2,
                    error: RecipeError::DuplicateEntry { first: 0 },
                }
            );
        }
    }

    #[test]
    fn parts_refusals_name_their_table_and_item() {
        use crate::profile::{Loop2, Seg2, SegKind};
        let valid = || RecipeParts {
            profiles: vec![builders::circle(0.5).unwrap()],
            sources: vec![String::from("panel")],
            slots: Vec::new(),
            policies: Vec::new(),
            imports: Vec::new(),
            nodes: vec![Node::new(unit_box())],
            root: NodeId(0),
        };
        assert!(Recipe::try_from_parts(valid()).is_ok());
        let refused = |edit: &dyn Fn(&mut RecipeParts)| {
            let mut parts = valid();
            edit(&mut parts);
            let error = Recipe::try_from_parts(parts).unwrap_err();
            (error.table, error.index, error.error)
        };
        let policy_profile = Profile2::simple(
            Loop2::new(vec![
                Seg2::line((1.0, 0.0)),
                Seg2::policy((1.0, 1.0), PolicyId(0), SegKind::Line),
                Seg2::line((0.0, 0.0)),
            ])
            .unwrap(),
        )
        .unwrap();
        assert_eq!(
            refused(&|p| p.profiles.push(policy_profile.clone())),
            (
                RecipeTable::Profiles,
                1,
                RecipeError::UnknownPolicy { policy: 0 }
            )
        );
        assert_eq!(
            refused(&|p| p.imports.push(exedra_mesh::Mesh::new())),
            (
                RecipeTable::Imports,
                0,
                RecipeError::InvalidImport { import: 0 }
            )
        );
        // Children come first: a node cannot reference itself or a later node.
        assert_eq!(
            refused(&|p| p.nodes.push(Node::new(NodeKind::Group {
                children: vec![NodeId(0), NodeId(1)],
            }))),
            (RecipeTable::Nodes, 1, RecipeError::UnknownNode { node: 1 })
        );
        // Nested references are checked, not only direct bindings.
        assert_eq!(
            refused(&|p| p.nodes.push(Node::new(NodeKind::Loft {
                sections: vec![
                    LoftSection::new(Placement3::IDENTITY, ProfileId(0)).with_source(SourceId(4)),
                    LoftSection::new(Placement3::translate(0.0, 0.0, 1.0), ProfileId(0)),
                ],
                policy: LoftPolicy::Ruled,
                caps: CapMode::Both,
            }))),
            (
                RecipeTable::Nodes,
                1,
                RecipeError::UnknownSource { source: 4 }
            )
        );
        assert_eq!(
            refused(&|p| p.nodes[0].material = Some(SlotId(0))),
            (RecipeTable::Nodes, 0, RecipeError::UnknownSlot { slot: 0 })
        );
        assert_eq!(
            refused(&|p| p.root = NodeId(3)),
            (RecipeTable::Root, 0, RecipeError::UnknownNode { node: 3 })
        );
        assert_eq!(
            refused(&|p| p.nodes.clear()),
            (RecipeTable::Root, 0, RecipeError::Empty)
        );
    }

    #[test]
    fn fingerprints_are_stable_and_content_sensitive() {
        let a = simple_recipe(3.0);
        let b = simple_recipe(3.0);
        assert_eq!(a.recipe_fingerprint(), b.recipe_fingerprint());
        let c = simple_recipe(4.0);
        assert_ne!(a.recipe_fingerprint(), c.recipe_fingerprint());
    }

    #[test]
    fn source_of_resolves_a_node_binding_without_exposing_interning() {
        // Diagnostics carry NodeId, while user-facing reports need the opaque
        // source string. The direct query must handle bound, unbound, and
        // hostile node ids without making callers traverse both IR tables.
        let recipe = simple_recipe(3.0);
        assert_eq!(recipe.source_of(recipe.root()), Some("test:panel"));

        let mirrored = recipe
            .mirrored(Plane3 {
                normal: [1.0, 0.0, 0.0],
                distance: 0.0,
            })
            .expect("valid mirror");
        assert_eq!(mirrored.source_of(recipe.root()), Some("test:panel"));
        assert_eq!(mirrored.source_of(mirrored.root()), None);
        assert_eq!(mirrored.source_of(NodeId(u32::MAX)), None);
    }

    #[test]
    fn fingerprints_are_merkle() {
        // Wrapping the same child in the same transform twice gives equal
        // hashes; changing the child changes the parent hash.
        let build = |height: f64| {
            let mut b = RecipeBuilder::new();
            let profile = b.add_profile(builders::rect_from_corner(2.0, 1.0).expect("rect"));
            let child = b
                .add_node(NodeKind::Extrude {
                    profile,
                    placement: Placement3::IDENTITY,
                    height,
                    caps: CapMode::Both,
                })
                .expect("valid");
            let parent = b
                .add_node(NodeKind::Transform {
                    child,
                    xf: Placement3::translate(1.0, 0.0, 0.0),
                })
                .expect("valid");
            b.finish(parent).expect("valid")
        };
        assert_eq!(
            build(2.0).recipe_fingerprint(),
            build(2.0).recipe_fingerprint()
        );
        assert_ne!(
            build(2.0).recipe_fingerprint(),
            build(2.5).recipe_fingerprint()
        );
    }

    #[test]
    fn mirrored_recipe_preserves_frozen_identity_tables() {
        // Mirroring is composition, not a rebuild: every existing id and
        // fingerprint must retain its meaning while one new root is appended.
        use crate::profile::{Loop2, Profile2, Seg2, SegKind};

        let mut builder = RecipeBuilder::new();
        let source = builder.source_ref("test:rafter/body");
        let issue = builder.source_ref("test:rafter/ambiguous-notch");
        let material = builder.material_slot("oak");
        let policy = builder.curve_policy("test:scribed-edge@1");
        let profile = Profile2::simple(
            Loop2::new(vec![
                Seg2::line((2.0, 0.0)),
                Seg2::line((2.0, 1.0)),
                Seg2::policy((0.0, 1.0), policy, SegKind::Line),
                Seg2::line((0.0, 0.0)),
            ])
            .expect("valid loop"),
        )
        .expect("valid profile");
        let profile = builder.add_profile(profile);
        let imported = exedra_mesh::Mesh::from_polygons(
            &[[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
            &[&[0, 1, 2]],
        )
        .expect("valid imported triangle");
        builder.add_import(imported).expect("valid import");
        let body = builder
            .add_node(
                Node::new(NodeKind::Extrude {
                    profile,
                    placement: Placement3::IDENTITY,
                    height: 3.0,
                    caps: CapMode::Both,
                })
                .with_source(source)
                .with_material(material)
                .with_issue(issue),
            )
            .expect("valid body");
        let recipe = builder.finish(body).expect("valid recipe");
        let original_root = recipe.root();
        let original_fingerprint = recipe.recipe_fingerprint();
        let original_nodes = recipe.nodes().to_vec();

        let plane = Plane3 {
            normal: [2.0, 0.0, 0.0],
            distance: 4.0,
        };
        let mirrored = recipe.mirrored(plane).expect("representable plane");
        let repeated = recipe.mirrored(plane).expect("representable plane");

        assert_eq!(recipe.root(), original_root);
        assert_eq!(recipe.recipe_fingerprint(), original_fingerprint);
        assert_eq!(recipe.nodes(), original_nodes);
        assert_eq!(mirrored.profiles(), recipe.profiles());
        assert_eq!(mirrored.sources(), recipe.sources());
        assert_eq!(mirrored.slots(), recipe.slots());
        assert_eq!(mirrored.policies(), recipe.policies());
        assert_eq!(&mirrored.nodes()[..recipe.nodes().len()], recipe.nodes());
        for index in 0..recipe.nodes().len() {
            let id = NodeId(len_u32(index + 1) - 1);
            assert_eq!(mirrored.fingerprint(id), recipe.fingerprint(id));
        }
        let mut original_import = Vec::new();
        let mut mirrored_import = Vec::new();
        mesh_canon_bytes(&recipe.imports()[0], &mut original_import);
        mesh_canon_bytes(&mirrored.imports()[0], &mut mirrored_import);
        assert_eq!(mirrored_import, original_import);

        let wrapper = mirrored.node(mirrored.root()).expect("new root exists");
        assert_eq!(
            wrapper.kind,
            NodeKind::Mirror {
                child: original_root,
                plane,
            }
        );
        assert_eq!(
            (wrapper.source, wrapper.material, wrapper.issue),
            (None, None, None)
        );
        assert_ne!(mirrored.recipe_fingerprint(), original_fingerprint);
        assert_eq!(mirrored.recipe_fingerprint(), repeated.recipe_fingerprint());
    }

    #[test]
    fn csg_operand_counts_are_bounded_by_provenance() {
        let mut b = RecipeBuilder::new();
        let body = b
            .add_node(NodeKind::Primitive {
                spec: PrimitiveSpec::Box { size: [1.0; 3] },
                placement: Placement3::IDENTITY,
            })
            .expect("valid box");
        assert!(
            b.add_node(NodeKind::Csg {
                op: CsgOp::Union,
                operands: vec![body; MAX_CSG_OPERANDS],
            })
            .is_ok()
        );
        assert_eq!(
            b.add_node(NodeKind::Csg {
                op: CsgOp::Union,
                operands: vec![body; MAX_CSG_OPERANDS + 1],
            }),
            Err(RecipeError::TooManyOperands {
                what: "csg operands",
                count: MAX_CSG_OPERANDS + 1,
                max: MAX_CSG_OPERANDS,
            })
        );
    }

    #[test]
    fn imports_with_custom_layers_are_refused() {
        // Anything an import carries that mesh_canon_bytes does not know how
        // to hash must be refused, not silently dropped from the fingerprint.
        use exedra_mesh::attributes::{AttrKey, Domain};

        let mut mesh = exedra_mesh::Mesh::from_polygons(
            &[[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
            &[&[0, 1, 2]],
        )
        .expect("valid imported triangle");
        let custom_weight = AttrKey::<f32>::new(Domain::Vertex, "custom.weight");
        mesh.define_sparse_layer(custom_weight)
            .expect("custom layer registers");

        let mut builder = RecipeBuilder::new();
        assert_eq!(
            builder.add_import(mesh),
            Err(RecipeError::UnsupportedImportLayer {
                import: 0,
                name: "custom.weight",
            })
        );
    }

    #[test]
    fn mirrored_recipe_rejects_planes_that_cannot_normalize() {
        // Bad scale encodings must fail at composition, before they can turn
        // reflection placement or emitted mesh coordinates into NaN/infinity.
        let recipe = simple_recipe(3.0);
        let original_fingerprint = recipe.recipe_fingerprint();
        let invalid = [
            Plane3 {
                normal: [0.0, 0.0, 0.0],
                distance: 0.0,
            },
            Plane3 {
                normal: [f64::NAN, 0.0, 0.0],
                distance: 0.0,
            },
            Plane3 {
                normal: [f64::MIN_POSITIVE, 0.0, 0.0],
                distance: 0.0,
            },
            Plane3 {
                normal: [f64::MAX, f64::MAX, f64::MAX],
                distance: 0.0,
            },
            Plane3 {
                normal: [1.0e-100, 0.0, 0.0],
                distance: f64::MAX,
            },
        ];

        for plane in invalid {
            assert!(matches!(
                recipe.mirrored(plane),
                Err(RecipeError::InvalidParameter { what: "plane" })
            ));
        }
        assert_eq!(recipe.recipe_fingerprint(), original_fingerprint);
        assert_eq!(recipe.nodes().len(), 1);
    }

    #[test]
    fn source_and_material_participate_in_identity() {
        let bare = {
            let mut b = RecipeBuilder::new();
            let profile = b.add_profile(builders::rect_from_corner(2.0, 1.0).expect("rect"));
            let n = b
                .add_node(NodeKind::Extrude {
                    profile,
                    placement: Placement3::IDENTITY,
                    height: 3.0,
                    caps: CapMode::Both,
                })
                .expect("valid");
            b.finish(n).expect("valid")
        };
        let sourced = simple_recipe(3.0);
        assert_ne!(bare.recipe_fingerprint(), sourced.recipe_fingerprint());
    }

    #[test]
    fn interning_dedups() {
        let mut b = RecipeBuilder::new();
        let s1 = b.source_ref("x:one");
        let s2 = b.source_ref("x:one");
        let s3 = b.source_ref("x:two");
        assert_eq!(s1, s2);
        assert_ne!(s1, s3);
        let m1 = b.material_slot("front");
        let m2 = b.material_slot("front");
        assert_eq!(m1, m2);
    }

    #[test]
    fn stretch_orientation_is_buildable_in_the_ir() {
        let mut b = RecipeBuilder::new();
        let profile = b.add_profile(builders::rect_from_corner(2.0, 1.0).expect("rect"));
        let body = b
            .add_node(NodeKind::Extrude {
                profile,
                placement: Placement3::IDENTITY,
                height: 1.0,
                caps: CapMode::Both,
            })
            .expect("valid");
        let stretch = b
            .add_node(NodeKind::Stretch {
                child: body,
                plane: Plane3 {
                    normal: [1.0, 0.0, 0.0],
                    distance: 1.0,
                },
                length: 0.5,
            })
            .expect("stretch encodes");
        assert!(b.finish(stretch).is_ok());
    }

    #[test]
    fn stretch_rejects_non_finite_lengths_at_construction() {
        let mut b = RecipeBuilder::new();
        let body = b
            .add_node(NodeKind::Primitive {
                spec: PrimitiveSpec::Box {
                    size: [2.0, 1.0, 1.0],
                },
                placement: Placement3::IDENTITY,
            })
            .unwrap();
        for length in [f64::NAN, f64::INFINITY] {
            assert_eq!(
                b.add_node(NodeKind::Stretch {
                    child: body,
                    plane: Plane3 {
                        normal: [1.0, 0.0, 0.0],
                        distance: 1.0,
                    },
                    length,
                }),
                Err(RecipeError::InvalidParameter {
                    what: "stretch length"
                })
            );
        }
    }

    #[test]
    #[expect(deprecated, reason = "pins the compatibility constructor")]
    fn placement_constructors() {
        let x = Placement3::rotate_x_then_translate(core::f64::consts::FRAC_PI_2, 1.0, 2.0, 3.0);
        // Rotating +Y by 90 degrees about X gives +Z.
        let y = [x.rows[0][1], x.rows[1][1], x.rows[2][1]];
        assert!(y[1].abs() < 1e-12 && (y[2] - 1.0).abs() < 1e-12);

        let p = Placement3::rotate_z_then_translate(core::f64::consts::FRAC_PI_2, 1.0, 2.0, 3.0);
        // Rotating +X by 90 degrees about Z gives +Y.
        let x = [p.rows[0][0], p.rows[1][0], p.rows[2][0]];
        assert!(x[0].abs() < 1e-12 && (x[1] - 1.0).abs() < 1e-12);
        let e = Placement3::euler_xyz_then_translate(
            0.0,
            0.0,
            core::f64::consts::FRAC_PI_2,
            [1.0, 2.0, 3.0],
        );
        assert!((e.rows[1][0] - 1.0).abs() < 1e-12);

        let axes = Placement3::from_axes(
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            [1.0, 0.0, 0.0],
            [4.0, 5.0, 6.0],
        );
        assert_eq!(
            axes.rows,
            [
                [0.0, 0.0, 1.0, 4.0],
                [1.0, 0.0, 0.0, 5.0],
                [0.0, 1.0, 0.0, 6.0]
            ]
        );

        let mut b = RecipeBuilder::new();
        let profile = b.add_profile(builders::rect_from_corner(1.0, 1.0).expect("rect"));
        assert_eq!(
            b.add_node(NodeKind::Extrude {
                profile,
                placement: Placement3 {
                    rows: [[f64::NAN; 4]; 3]
                },
                height: 1.0,
                caps: CapMode::Both,
            }),
            Err(RecipeError::InvalidParameter { what: "placement" })
        );
    }

    #[test]
    fn explicit_euler_constructors_distinguish_fixed_and_moving_axes() {
        // Mixed-axis rotations do not commute. This basis-vector trap makes
        // the documented axis space observable: fixed X then fixed Y sends
        // +Y to +X, while body X then body Y' sends it to +Z.
        let quarter_turn = core::f64::consts::FRAC_PI_2;
        let translation = [4.0, 5.0, 6.0];
        let extrinsic = Placement3::euler_extrinsic_xyz_then_translate(
            quarter_turn,
            quarter_turn,
            0.0,
            translation,
        );
        let intrinsic = Placement3::euler_intrinsic_xyz_then_translate(
            quarter_turn,
            quarter_turn,
            0.0,
            translation,
        );
        let transform_direction = |placement: Placement3, direction: [f64; 3]| {
            placement
                .rows
                .map(|row| row[0] * direction[0] + row[1] * direction[1] + row[2] * direction[2])
        };

        let fixed_axes = transform_direction(extrinsic, [0.0, 1.0, 0.0]);
        let moving_axes = transform_direction(intrinsic, [0.0, 1.0, 0.0]);
        for (actual, expected) in fixed_axes.into_iter().zip([1.0, 0.0, 0.0]) {
            assert!((actual - expected).abs() < 1e-12);
        }
        for (actual, expected) in moving_axes.into_iter().zip([0.0, 0.0, 1.0]) {
            assert!((actual - expected).abs() < 1e-12);
        }
        assert_eq!(
            extrinsic.rows.map(|row| row[3]),
            translation,
            "translation follows the completed rotation"
        );
        assert_eq!(intrinsic.rows.map(|row| row[3]), translation);
    }

    #[test]
    #[expect(deprecated, reason = "pins the compatibility constructor")]
    fn unqualified_euler_constructor_retains_its_extrinsic_matrix() {
        // Existing recipes must not change while callers migrate to the
        // explicit name: the compatibility entry point remains bit-identical.
        let angles = [0.37, -0.61, 0.83];
        let translation = [4.0, 5.0, 6.0];
        assert_eq!(
            Placement3::euler_xyz_then_translate(angles[0], angles[1], angles[2], translation,),
            Placement3::euler_extrinsic_xyz_then_translate(
                angles[0],
                angles[1],
                angles[2],
                translation,
            )
        );
    }

    #[test]
    fn explicit_euler_matrices_match_sequential_axis_rotations() {
        // An all-nonzero oracle catches sign, axis, and multiplication-order
        // mistakes that a single-axis example or symmetric quarter turn can
        // hide. The oracle applies each elementary rotation independently.
        let angles = [0.37, -0.61, 0.83];
        let direction = [0.2, -0.4, 0.7];
        let rotate_x = |v: [f64; 3], angle: f64| {
            let (s, c) = libm::sincos(angle);
            [v[0], c * v[1] - s * v[2], s * v[1] + c * v[2]]
        };
        let rotate_y = |v: [f64; 3], angle: f64| {
            let (s, c) = libm::sincos(angle);
            [c * v[0] + s * v[2], v[1], -s * v[0] + c * v[2]]
        };
        let rotate_z = |v: [f64; 3], angle: f64| {
            let (s, c) = libm::sincos(angle);
            [c * v[0] - s * v[1], s * v[0] + c * v[1], v[2]]
        };
        let apply = |placement: Placement3| {
            placement
                .rows
                .map(|row| row[0] * direction[0] + row[1] * direction[1] + row[2] * direction[2])
        };

        let extrinsic = apply(Placement3::euler_extrinsic_xyz_then_translate(
            angles[0], angles[1], angles[2], [0.0; 3],
        ));
        let expected_extrinsic = rotate_z(
            rotate_y(rotate_x(direction, angles[0]), angles[1]),
            angles[2],
        );
        let intrinsic = apply(Placement3::euler_intrinsic_xyz_then_translate(
            angles[0], angles[1], angles[2], [0.0; 3],
        ));
        let expected_intrinsic = rotate_x(
            rotate_y(rotate_z(direction, angles[2]), angles[1]),
            angles[0],
        );

        for (actual, expected) in extrinsic.into_iter().zip(expected_extrinsic) {
            assert!((actual - expected).abs() < 1e-12);
        }
        for (actual, expected) in intrinsic.into_iter().zip(expected_intrinsic) {
            assert!((actual - expected).abs() < 1e-12);
        }
    }

    #[test]
    fn golden_recipe_fingerprint() {
        // Compatibility pin for canonical encoding + FNV-128. A change here
        // is a schema change: bump EVAL_SCHEMA_VERSION deliberately.
        let r = simple_recipe(3.0);
        assert_eq!(
            r.recipe_fingerprint().0,
            0x4fb9f01a59c90666bfe5bbb837298393,
            "canonical encoding changed; bump EVAL_SCHEMA_VERSION"
        );
    }

    #[test]
    fn grid_surface_validation() {
        let grid = |points: Vec<[f64; 3]>, rows, cols, close_u, close_w, thickness| {
            let mut b = RecipeBuilder::new();
            b.add_node(NodeKind::GridSurface {
                points,
                rows,
                cols,
                close_u,
                close_w,
                thickness,
                placement: Placement3::IDENTITY,
            })
            .map(|_| ())
        };
        let flat = |rows: u32, cols: u32| -> Vec<[f64; 3]> {
            (0..rows)
                .flat_map(|r| (0..cols).map(move |c| [f64::from(c), f64::from(r), 0.0]))
                .collect()
        };
        assert!(grid(flat(2, 2), 2, 2, false, false, None).is_ok());
        assert!(grid(flat(2, 2), 2, 2, false, false, Some(0.5)).is_ok());
        // Too small.
        assert!(matches!(
            grid(flat(1, 2), 1, 2, false, false, None),
            Err(RecipeError::InvalidParameter { what: "grid size" })
        ));
        // Closed directions need at least 3 samples.
        assert!(matches!(
            grid(flat(2, 2), 2, 2, true, false, None),
            Err(RecipeError::InvalidParameter { what: "grid size" })
        ));
        assert!(grid(flat(3, 2), 3, 2, true, false, None).is_ok());
        // Point count must match rows * cols.
        assert!(matches!(
            grid(flat(2, 2), 2, 3, false, false, None),
            Err(RecipeError::InvalidParameter {
                what: "grid point count"
            })
        ));
        // Non-finite points.
        let mut bad = flat(2, 2);
        bad[3] = [f64::NAN, 0.0, 0.0];
        assert!(matches!(
            grid(bad, 2, 2, false, false, None),
            Err(RecipeError::InvalidParameter { what: "grid point" })
        ));
        // Duplicate adjacent points.
        let mut dup = flat(2, 2);
        dup[1] = dup[0];
        assert!(matches!(
            grid(dup, 2, 2, false, false, None),
            Err(RecipeError::InvalidParameter {
                what: "grid duplicate adjacent point"
            })
        ));
        // Thickness must be positive and finite.
        assert!(matches!(
            grid(flat(2, 2), 2, 2, false, false, Some(0.0)),
            Err(RecipeError::InvalidParameter {
                what: "grid thickness"
            })
        ));
    }

    #[test]
    fn grid_surface_fingerprint_separates_flags() {
        let build = |close_u: bool, thickness: Option<f64>| {
            let mut b = RecipeBuilder::new();
            let points: Vec<[f64; 3]> = (0..3)
                .flat_map(|r| (0..3).map(move |c| [f64::from(c), f64::from(r), 0.0]))
                .collect();
            let n = b
                .add_node(NodeKind::GridSurface {
                    points,
                    rows: 3,
                    cols: 3,
                    close_u,
                    close_w: false,
                    thickness,
                    placement: Placement3::IDENTITY,
                })
                .expect("valid");
            b.finish(n).expect("valid").recipe_fingerprint()
        };
        let base = build(false, None);
        assert_ne!(base, build(true, None), "close_u must change identity");
        assert_ne!(
            base,
            build(false, Some(0.5)),
            "thickness must change identity"
        );
        assert_eq!(base, build(false, None), "identity is deterministic");
    }
}
