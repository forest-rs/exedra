// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Authoring graphs as constructive recipes.
//!
//! Each authoring node maps onto recipe nodes, one to one but for the
//! wrappers a placement needs. A solid is built in its own local
//! coordinates beneath the placement, or the attachment, that moves it, so
//! that an operation authored in those coordinates is written beneath the
//! same wrappers, as authored, and is never moved out to the placed solid
//! and back, which would round. Only a Boolean's result has no local
//! form: an operation on it is turned into the recipe's coordinates by
//! its construction frame's turn, and moved there by a translation that
//! lowering takes back out exactly beneath it, so it rounds only as the
//! turn does, never by where the result lies. Each root is then built
//! natively by
//! `exedra_compile`'s recipe lowering, whose operations become the part's
//! evidence and whose refusals become diagnostics naming the authoring
//! node.

use super::*;
use exedra_analytic::{
    body::FaceId,
    geometry::intersection::SectionError,
    halfspace::{ClipError, ClipPolicy, HalfSpace},
    machining::{
        BoreDepth, BoreError, BoreStep, BoreTool, CylinderTool, MachiningError, MachiningPolicy,
        PassageError,
    },
    rectilinear::{FaceRefusal, Operand, RectilinearError, RectilinearPolicy},
};
use exedra_compile::{
    LoweredRecipe, NativeBooleanError, NativeLoweringError, NativeLoweringPolicy, NativeOperation,
    rigid_inverse,
};
use exedra_constructive::{
    ir::{
        BoreEnd, BoreStep as RecipeBoreStep, CapMode, CornerFinish, CsgOp, ExtrusionEnd,
        LoftPolicy as Interpolation, LoftSection as RecipeSection, Node as RecipeNode, NodeId,
        NodeKind, Passage, Path3, Plane3, PlaneSide, ProfileId, Recipe, RecipeError, RecipeParts,
        RecipeTable, SectionLaw, SourceId,
    },
    section::CutCap,
    source_map::SurfaceOrigin,
    tessellate::Feature,
    workplane::{SurfaceSelector, WorkplaneAttachment, WorkplaneError},
};
use exedra_math::dot;

/// Where a solid's construction coordinates lie: the placements that
/// place them, outermost first, exactly as lowering chains them. A placed
/// solid's is its placement; a solid on a face takes its host's, then the
/// face's frame in the host's own coordinates, and its offset across the
/// face. Nothing is composed into one `f64` frame, whose turn and
/// translation would round.
#[derive(Clone, Debug)]
struct Frame(Vec<Placement3>);

/// Where an authoring node's local coordinates lie in those of its recipe
/// node beneath the placements and attachments [`Translation::within`]
/// descends.
#[derive(Clone, Copy, Debug)]
enum Inner {
    /// They are the same: the solid is built in its own coordinates, as all
    /// but a Boolean's result are.
    Local,
    /// They are the recipe's: a Boolean's result, which its frame places.
    World,
}

/// One natively built root.
#[derive(Debug)]
pub(crate) struct BuiltPart {
    /// The root's name.
    pub name: String,
    /// Its native solid.
    pub source: NativeSource,
    /// What its operations did, where it has any.
    pub evidence: Option<MachiningEvidence>,
    /// The origin of each face a selector can name.
    pub surfaces: Vec<(FaceId, SurfaceOrigin)>,
    /// The faces that merge surfaces of several origins.
    pub merged: Vec<FaceId>,
}

/// An authoring graph being written as recipe nodes.
struct Translation<'a> {
    request: &'a [Node],
    profiles: &'a [AuthoredProfile],
    paths: &'a [Path3],
    labels: &'a BTreeMap<String, SegTag>,
    policy: NativeLoweringPolicy,
    /// Recipe profiles, and the recipe profile of each authored one used.
    recipe_profiles: Vec<Profile2>,
    converted: BTreeMap<u32, ProfileId>,
    sources: Vec<String>,
    nodes: Vec<RecipeNode>,
    /// The authoring node each recipe node was written for.
    origin: Vec<usize>,
    /// Each authoring node's recipe node, and the frame its local
    /// coordinates are measured in.
    at: Vec<NodeId>,
    frames: Vec<Frame>,
    /// Where each authoring node's local coordinates lie in its recipe
    /// node's.
    inner: Vec<Inner>,
    /// Each recipe node already built natively, as a root or a face's
    /// support, so that no subtree is built twice.
    lowered: BTreeMap<NodeId, LoweredRecipe>,
}

/// The authoring graph `nodes` built natively, one part for each of
/// `roots`.
pub(super) fn build(
    nodes: &[Node],
    roots: &[Root],
    profiles: &[AuthoredProfile],
    paths: &[Path3],
    labels: &BTreeMap<String, SegTag>,
    separation: f64,
) -> Result<Vec<BuiltPart>, Error> {
    let mut translation = Translation {
        request: nodes,
        profiles,
        paths,
        labels,
        policy: NativeLoweringPolicy {
            boolean: RectilinearPolicy {
                max_cells: 32_768,
                max_face_tests: 4_000_000,
                minimum_spacing: separation,
                geometry_gap: separation,
            },
            machining: MachiningPolicy {
                separation,
                geometry_gap: separation,
                min_axis_dot: 0.05,
            },
            clip: ClipPolicy {
                geometry_gap: separation,
                vertex_clearance: separation,
            },
            ..NativeLoweringPolicy::new(ProfilePolicy::new(separation))
        },
        recipe_profiles: Vec::new(),
        converted: BTreeMap::new(),
        sources: Vec::new(),
        nodes: Vec::new(),
        origin: Vec::new(),
        at: Vec::with_capacity(nodes.len()),
        frames: Vec::with_capacity(nodes.len()),
        inner: Vec::with_capacity(nodes.len()),
        lowered: BTreeMap::new(),
    };
    for (index, node) in nodes.iter().enumerate() {
        translation.translate(index, node)?;
    }
    roots
        .iter()
        .map(|root| {
            let at = translation.at[root.node as usize];
            translation.lower(at)?;
            let lowered = &translation.lowered[&at];
            Ok(BuiltPart {
                name: root.name.clone(),
                source: lowered.source.clone(),
                evidence: translation.evidence(lowered),
                surfaces: lowered.surfaces.clone(),
                merged: lowered.merged.clone(),
            })
        })
        .collect()
}

impl Translation<'_> {
    /// Writes recipe nodes for authoring node `index`.
    fn translate(&mut self, index: usize, node: &Node) -> Result<(), Error> {
        let failure = |code: &'static str, operation: &'static str, message: String| {
            Error::new(code, operation, message).node(index)
        };
        let inner = match node {
            Node::Union { .. } | Node::Intersect { .. } | Node::Subtract { .. } => Inner::World,
            // An operation is written in its base's own coordinates, even a
            // Boolean's result's, so its result has a local form.
            Node::IntersectHalfSpace { .. }
            | Node::ThroughBore { .. }
            | Node::SubtractThroughCylinder { .. }
            | Node::SubtractParallelPassages { .. }
            | Node::SubtractBore { .. } => Inner::Local,
            Node::AxialFinish { base, .. } | Node::Pocket { base, .. } => {
                self.inner[*base as usize]
            }
            _ => Inner::Local,
        };
        let (at, frame) = match node {
            Node::Extrude {
                profile,
                height,
                placement,
            } => {
                let kind = NodeKind::Extrude {
                    profile: self.profile(*profile, [0.0; 2])?,
                    placement: Placement3::IDENTITY,
                    height: *height,
                    caps: CapMode::Both,
                };
                self.placed(index, kind, placement.frame())
            }
            Node::Revolve {
                profile,
                angle,
                placement,
            } => {
                let kind = NodeKind::Revolve {
                    profile: self.profile(*profile, [0.0; 2])?,
                    placement: Placement3::IDENTITY,
                    sweep: *angle,
                    caps: CapMode::Both,
                };
                self.placed(index, kind, placement.frame())
            }
            Node::SphericalCap {
                radius,
                height,
                placement,
            } => {
                // The analytic cap's own profile, about the axis.
                let cap = Revolution::spherical_cap(
                    *radius,
                    *height,
                    Placement3::IDENTITY,
                    &self.policy.profile,
                )
                .map_err(|error| spherical_cap_error(error, index, *radius, *height))?;
                let profile = Profile2::from_profile(cap.profile()).map_err(|error| {
                    failure(
                        "revolve.cap.profile",
                        "solid.sphericalCap",
                        error.to_string(),
                    )
                })?;
                self.recipe_profiles.push(profile);
                let kind = NodeKind::Revolve {
                    profile: ProfileId(len_u32(self.recipe_profiles.len() - 1)),
                    placement: Placement3::IDENTITY,
                    sweep: core::f64::consts::TAU,
                    caps: CapMode::Both,
                };
                self.placed(index, kind, placement.frame())
            }
            Node::Sweep {
                profile,
                path,
                placement,
            } => {
                let sweep = NodeKind::Sweep {
                    profile: self.profile(*profile, [0.0; 2])?,
                    path: self.paths[*path as usize].clone(),
                    section: SectionLaw::IDENTITY,
                    caps: CapMode::Both,
                };
                self.placed(index, sweep, placement.frame())
            }
            Node::Loft {
                sections,
                placement,
            } => {
                let sections = sections
                    .iter()
                    .map(|section| {
                        let profile = self.profile(section.profile, [0.0; 2])?;
                        Ok(RecipeSection::new(section.placement.frame(), profile))
                    })
                    .collect::<Result<_, Error>>()?;
                let loft = NodeKind::Loft {
                    sections,
                    policy: Interpolation::Ruled,
                    caps: CapMode::Both,
                };
                self.placed(index, loft, placement.frame())
            }
            Node::Union { base, other }
            | Node::Intersect { base, other }
            | Node::Subtract { base, other } => {
                let op = match node {
                    Node::Union { .. } => CsgOp::Union,
                    Node::Intersect { .. } => CsgOp::Intersection,
                    _ => CsgOp::Difference,
                };
                let operands = alloc::vec![self.at[*base as usize], self.at[*other as usize]];
                let kind = NodeKind::Csg { op, operands };
                (
                    self.push(index, kind, None),
                    self.frames[*base as usize].clone(),
                )
            }
            Node::IntersectHalfSpace {
                base,
                point,
                normal,
                feature,
            } => {
                // The half-space's own checks keep their diagnostics.
                HalfSpace::new(*point, *normal).map_err(|error| {
                    halfspace_error(ClipError::Geometry(error), feature.clone()).node(index)
                })?;
                let tag = self.tag(feature.as_deref());
                let at = self.machined(index, *base, |child| {
                    let distance = dot(*normal, *point);
                    NodeKind::PlaneCut {
                        child,
                        plane: Plane3 {
                            normal: *normal,
                            distance,
                        },
                        side: PlaneSide::Negative,
                        cap: CutCap {
                            region: u32::MAX,
                            material: None,
                            tag,
                        },
                    }
                });
                (at, self.frames[*base as usize].clone())
            }
            Node::ThroughBore {
                base,
                point,
                direction,
                radius,
                separation,
                feature,
            }
            | Node::SubtractThroughCylinder {
                base,
                point,
                direction,
                radius,
                separation,
                feature,
            } => {
                // The cut's own checks keep their diagnostics.
                let refused = |error| machining_error(error, node.operation(), feature.clone());
                CylinderTool::new(*point, *direction, *radius)
                    .map_err(|error| refused(MachiningError::Geometry(error)).node(index))?;
                if !clear(*separation) {
                    return Err(refused(MachiningError::InvalidPolicy).node(index));
                }
                let tag = self.tag(feature.as_deref());
                let at = self.machined(index, *base, |base| NodeKind::Passages {
                    base,
                    passages: alloc::vec![Passage {
                        point: *point,
                        direction: *direction,
                        radius: *radius,
                    }],
                    tag,
                    clearance: Some(*separation),
                });
                (at, self.frames[*base as usize].clone())
            }
            Node::SubtractParallelPassages {
                base,
                tools,
                separation,
                feature,
            } => {
                // The cut's own checks keep their diagnostics.
                for (tool, input) in tools.iter().enumerate() {
                    CylinderTool::new(input.point, input.direction, input.radius).map_err(
                        |error| {
                            let mut diagnostic =
                                Error::new("passages.tool", node.operation(), error.to_string())
                                    .node(index);
                            diagnostic.context_mut().tool = Some(tool);
                            diagnostic
                        },
                    )?;
                }
                if !clear(*separation) {
                    let error = PassageError::Machining(MachiningError::InvalidPolicy);
                    return Err(passages_error(error, node).node(index));
                }
                let tag = self.tag(feature.as_deref());
                let at = self.machined(index, *base, |base| NodeKind::Passages {
                    base,
                    passages: tools
                        .iter()
                        .map(|tool| Passage {
                            point: tool.point,
                            direction: tool.direction,
                            radius: tool.radius,
                        })
                        .collect(),
                    tag,
                    clearance: Some(*separation),
                });
                (at, self.frames[*base as usize].clone())
            }
            Node::SubtractBore {
                base,
                entry,
                direction,
                steps,
                separation,
                feature,
            } => {
                // The bore's own checks name the step at fault.
                let checked: Vec<_> = steps
                    .iter()
                    .map(|step| BoreStep {
                        radius: step.radius,
                        end: match step.depth {
                            InputBoreDepth::Finite(depth) => BoreDepth::ToDepth(depth),
                            InputBoreDepth::Through(_) => BoreDepth::Through,
                        },
                    })
                    .collect();
                BoreTool::new(*entry, *direction, &checked)
                    .map_err(|error| bore_error(error, feature.clone()).node(index))?;
                if !clear(*separation) {
                    let error = BoreError::Machining(MachiningError::InvalidPolicy);
                    return Err(bore_error(error, feature.clone()).node(index));
                }
                let steps = steps
                    .iter()
                    .map(|step| RecipeBoreStep {
                        radius: step.radius,
                        end: match step.depth {
                            InputBoreDepth::Finite(depth) => BoreEnd::Depth(depth),
                            InputBoreDepth::Through(_) => BoreEnd::Through,
                        },
                    })
                    .collect();
                let tag = self.tag(feature.as_deref());
                let at = self.machined(index, *base, |base| NodeKind::Bore {
                    base,
                    entry: *entry,
                    direction: *direction,
                    steps,
                    tag,
                    clearance: Some(*separation),
                });
                (at, self.frames[*base as usize].clone())
            }
            Node::AxialFinish {
                base,
                feature,
                treatment,
                size,
                transition,
            } => {
                let tag = self.tag(Some(feature)).ok_or_else(|| {
                    failure(
                        "selection.missing",
                        "solid.axialFinish",
                        format!("No feature named '{feature}' was authored"),
                    )
                })?;
                let finish = match treatment {
                    FinishKind::Fillet => CornerFinish::Fillet { radius: *size },
                    FinishKind::Chamfer => CornerFinish::Chamfer { distance: *size },
                };
                let transition = self.tag(Some(transition));
                let at = self.within(index, self.at[*base as usize], |this, mut target| {
                    // A finish treats the extrusion beneath any pockets,
                    // which are then cut again into the finished extrusion.
                    let mut pockets = Vec::new();
                    while let NodeKind::Pocket { base, .. } = this.nodes[target.0 as usize].kind {
                        pockets.push(target);
                        target = base;
                    }
                    let kind = NodeKind::AxialFinish {
                        base: target,
                        tag,
                        finish,
                        transition,
                    };
                    let mut at = this.push(index, kind, None);
                    for pocket in pockets.into_iter().rev() {
                        let mut node = this.nodes[pocket.0 as usize].clone();
                        if let NodeKind::Pocket { base, .. } = &mut node.kind {
                            *base = at;
                        }
                        this.nodes.push(node);
                        this.origin.push(index);
                        at = NodeId(len_u32(this.nodes.len() - 1));
                    }
                    at
                });
                (at, self.frames[*base as usize].clone())
            }
            Node::Pocket {
                base,
                profile,
                end,
                depth,
                at,
            } => {
                let feature = self.profiles[*profile as usize].feature;
                let label = feature.and_then(|tag| self.name(tag));
                // A region that is no profile is the pocket's own refusal.
                let region = *profile as usize;
                let profile = self.profile(*profile, *at).map_err(|error| {
                    Error::new("pocket.profile", "solid.pocket", error.message)
                        .node(index)
                        .profile(region)
                })?;
                let end = match end {
                    InputEnd::Start => ExtrusionEnd::Start,
                    InputEnd::End => ExtrusionEnd::End,
                };
                let at = self.within(index, self.at[*base as usize], |this, base| {
                    let kind = NodeKind::Pocket {
                        base,
                        profile,
                        end,
                        depth: *depth,
                        tag: feature,
                    };
                    this.push(index, kind, label)
                });
                (at, self.frames[*base as usize].clone())
            }
            Node::OnFace {
                host,
                face,
                profile,
                height,
                offset,
                at,
            } => {
                let support = self.at[*host as usize];
                let surface = match face {
                    FaceSelector::Cap {
                        end: InputEnd::Start,
                    } => SurfaceSelector::StartCap,
                    FaceSelector::Cap { end: InputEnd::End } => SurfaceSelector::EndCap,
                    FaceSelector::Floor { feature } => {
                        SurfaceSelector::SourceFloor(feature.clone())
                    }
                };
                let (plane, local) = self.face_frame(index, support, face, &surface)?;
                let column = |k: usize| plane.rows.map(|row| row[k]);
                let profile = self.profile(*profile, [0.0; 2])?;
                let child = NodeKind::Extrude {
                    profile,
                    placement: Placement3::IDENTITY,
                    height: *height,
                    caps: CapMode::Both,
                };
                let at = Placement3::translate(at[0], at[1], *offset);
                let (child, _) = self.placed(index, child, at);
                let kind = NodeKind::OnWorkplane {
                    support,
                    child,
                    attachment: WorkplaneAttachment {
                        surface,
                        anchor: column(3),
                        projection: column(2),
                        x_direction: column(0),
                    },
                };
                // The boss's coordinates: on the face, in the host's own,
                // which its frame places.
                let mut frame = self.frames[*host as usize].clone();
                frame.0.extend([local, at]);
                (self.push(index, kind, None), frame)
            }
        };
        self.at.push(at);
        self.frames.push(frame);
        self.inner.push(inner);
        Ok(())
    }

    /// A solid built in its local coordinates, `kind`, moved by `frame`,
    /// for authoring node `index`: its node, and `frame`.
    fn placed(&mut self, index: usize, kind: NodeKind, frame: Placement3) -> (NodeId, Frame) {
        let child = self.push(index, kind, None);
        let kind = NodeKind::Transform { child, xf: frame };
        (self.push(index, kind, None), Frame(alloc::vec![frame]))
    }

    /// The node `build` makes of authoring node `base`'s solid, given the
    /// recipe node it operates on, written for authoring node `index` in
    /// `base`'s own coordinates, exactly as authored.
    ///
    /// A solid with a local form is operated on in it, beneath the wrappers
    /// that place it, which are rewritten around the result. A Boolean's
    /// result stands in the recipe's coordinates, where its first solid's
    /// placements place it: the operation is written beneath those
    /// placements, over the result with their rigid inverses between, which
    /// lowering cancels against the placements exactly, so the operation is
    /// in the result's own coordinates, and nothing about it rounds.
    fn machined(
        &mut self,
        index: usize,
        base: u32,
        build: impl FnOnce(NodeId) -> NodeKind,
    ) -> NodeId {
        let node = self.at[base as usize];
        match self.inner[base as usize] {
            Inner::Local => self.within(index, node, |this, target| {
                let kind = build(target);
                this.push(index, kind, None)
            }),
            Inner::World => {
                let Frame(placements) = self.frames[base as usize].clone();
                let placements: Vec<_> = placements
                    .into_iter()
                    .filter(|&placement| placement != Placement3::IDENTITY)
                    .collect();
                let mut child = node;
                for &placement in &placements {
                    let xf = rigid_inverse(placement);
                    child = self.push(index, NodeKind::Transform { child, xf }, None);
                }
                let mut node = self.push(index, build(child), None);
                for &xf in placements.iter().rev() {
                    node = self.push(index, NodeKind::Transform { child: node, xf }, None);
                }
                node
            }
        }
    }

    /// `build` applied to the solid `node` places, beneath any placements
    /// and attachments, which are rewritten around the result: a pocket or
    /// a finish of a placed or face-mounted extrusion is the extrusion's.
    fn within(
        &mut self,
        index: usize,
        node: NodeId,
        build: impl FnOnce(&mut Self, NodeId) -> NodeId,
    ) -> NodeId {
        let kind = match self.nodes[node.0 as usize].kind.clone() {
            NodeKind::OnWorkplane {
                support,
                child,
                attachment,
            } => NodeKind::OnWorkplane {
                support,
                child: self.within(index, child, build),
                attachment,
            },
            NodeKind::Transform { child, xf } => NodeKind::Transform {
                child: self.within(index, child, build),
                xf,
            },
            _ => return build(self, node),
        };
        self.push(index, kind, None)
    }

    /// Appends a recipe node written for authoring node `index`.
    fn push(&mut self, index: usize, kind: NodeKind, label: Option<String>) -> NodeId {
        let mut node = RecipeNode::new(kind);
        if let Some(label) = label {
            let source = match self.sources.iter().position(|known| *known == label) {
                Some(at) => at,
                None => {
                    self.sources.push(label);
                    self.sources.len() - 1
                }
            };
            node = node.with_source(SourceId(len_u32(source)));
        }
        self.nodes.push(node);
        self.origin.push(index);
        NodeId(len_u32(self.nodes.len() - 1))
    }

    /// The recipe form of authored profile `profile`, moved by `offset`.
    fn profile(&mut self, profile: u32, offset: [f64; 2]) -> Result<ProfileId, Error> {
        if offset == [0.0; 2]
            && let Some(id) = self.converted.get(&profile)
        {
            return Ok(*id);
        }
        let failure = |message: String| {
            Error::new("profile.invalid", "profile.build", message).profile(profile as usize)
        };
        let mut converted = Profile2::from_profile(&self.profiles[profile as usize].geometry)
            .map_err(|error| failure(error.to_string()))?;
        if offset != [0.0; 2] {
            converted = converted
                .translated((offset[0], offset[1]))
                .map_err(|error| failure(error.to_string()))?;
        }
        self.recipe_profiles.push(converted);
        let id = ProfileId(len_u32(self.recipe_profiles.len() - 1));
        if offset == [0.0; 2] {
            self.converted.insert(profile, id);
        }
        Ok(id)
    }

    fn tag(&self, feature: Option<&str>) -> Option<SegTag> {
        feature.and_then(|name| self.labels.get(name).copied())
    }

    fn name(&self, tag: SegTag) -> Option<String> {
        self.labels
            .iter()
            .find(|(_, value)| **value == tag)
            .map(|(name, _)| name.clone())
    }

    /// The recipe rooted at `root`.
    fn recipe(&self, root: NodeId) -> Result<Recipe, Error> {
        Recipe::try_from_parts(RecipeParts {
            profiles: self.recipe_profiles.clone(),
            sources: self.sources.clone(),
            slots: Vec::new(),
            policies: Vec::new(),
            imports: Vec::new(),
            nodes: self.nodes.clone(),
            root,
        })
        .map_err(|error| {
            let node = match error.table {
                RecipeTable::Nodes => self.origin.get(error.index).copied(),
                _ => None,
            };
            let (code, operation) = match (&error.error, node.map(|n| &self.request[n])) {
                (
                    RecipeError::InvalidParameter {
                        what: "pocket base",
                    },
                    _,
                ) => ("operation.unsupportedFamily", "solid.pocket"),
                // A region with holes is refused for the pocket's profile.
                (
                    RecipeError::InvalidParameter {
                        what: "pocket profile holes",
                    },
                    _,
                ) => ("pocket.profile", "solid.pocket"),
                (
                    RecipeError::InvalidParameter {
                        what: "axial finish base",
                    },
                    _,
                ) => ("operation.unsupportedFamily", "solid.axialFinish"),
                (_, Some(node)) => (node.code("invalid"), node.operation()),
                (_, None) => ("document.invalid", "document.build"),
            };
            let diagnostic = Error::new(code, operation, error.to_string());
            match node {
                Some(node) => diagnostic.node(node),
                None => diagnostic,
            }
        })
    }

    /// Builds the recipe rooted at `root` natively into `lowered`, unless
    /// it is there already.
    fn lower(&mut self, root: NodeId) -> Result<(), Error> {
        if !self.lowered.contains_key(&root) {
            let lowered = NativeSource::lower_recipe(&self.recipe(root)?, &self.policy)
                .map_err(|error| self.lowering_error(error))?;
            self.lowered.insert(root, lowered);
        }
        Ok(())
    }

    /// The planar frame of the face `face` names on the native `support`,
    /// for authoring node `index`, as the support reports it, and in the
    /// support's own coordinates, exactly.
    fn face_frame(
        &mut self,
        index: usize,
        support: NodeId,
        face: &FaceSelector,
        surface: &SurfaceSelector,
    ) -> Result<(Placement3, Placement3), Error> {
        if let FaceSelector::Floor { feature } = face
            && !self.labels.contains_key(feature)
        {
            return Err(Error::new(
                "selection.missing",
                "workplane.floor",
                format!("No feature named '{feature}' was authored"),
            )
            .node(index));
        }
        self.lower(support)?;
        let lowered = &self.lowered[&support];
        let wanted = |origin: &SurfaceOrigin| match surface {
            SurfaceSelector::StartCap => origin.feature == Feature::CapStart,
            SurfaceSelector::EndCap => origin.feature == Feature::CapEnd,
            SurfaceSelector::SourceFloor(label) => {
                origin.feature == Feature::PocketFloor && origin.source.as_deref() == Some(label)
            }
            _ => false,
        };
        let mut faces = lowered
            .surfaces
            .iter()
            .filter(|(_, origin)| wanted(origin))
            .map(|(face, _)| *face);
        let found = faces.next();
        let missing = match face {
            FaceSelector::Cap { .. } => Error::new(
                "selection.missingCap",
                "workplane.cap",
                "This construction end has no cap",
            ),
            FaceSelector::Floor { feature } => Error::new(
                "selection.floor",
                "workplane.floor",
                format!("Feature '{feature}': no single pocket floor carries it"),
            ),
        };
        let (Some(found), None) = (found, faces.next()) else {
            return Err(missing.node(index));
        };
        if lowered.merged.contains(&found) {
            return Err(Error::new(
                "selection.merged",
                "workplane",
                "The face merges this surface with others, so it cannot stand for it alone",
            )
            .node(index));
        }
        let invalid =
            |error: String| Error::new("workplane.invalid", "workplane", error).node(index);
        let reported = lowered
            .source
            .planar_frame(found)
            .map_err(|error| invalid(error.to_string()))?;
        let local = lowered
            .source
            .geometry()
            .body_planar_frame(found)
            .map_err(|error| invalid(error.to_string()))?;
        Ok((reported, local))
    }

    /// What the native operations building `lowered` did, as authored.
    fn evidence(&self, lowered: &LoweredRecipe) -> Option<MachiningEvidence> {
        if lowered.operations.is_empty() {
            return None;
        }
        let mut evidence = MachiningEvidence {
            reports: Vec::new(),
            operations: Vec::new(),
            integrals: lowered
                .source
                .volume()
                .ok()
                .zip(lowered.source.surface_area().ok())
                .map(Into::into),
        };
        for operation in &lowered.operations {
            match operation {
                NativeOperation::Arrangement { node, report, .. } => {
                    let index = self.origin[node.0 as usize];
                    let (Node::Union { base, other }
                    | Node::Intersect { base, other }
                    | Node::Subtract { base, other }) = &self.request[index]
                    else {
                        continue;
                    };
                    evidence
                        .operations
                        .push(AuthoredSolidOperation::Rectilinear {
                            node: index,
                            left: *base,
                            right: *other,
                            report: report.clone(),
                        });
                }
                NativeOperation::ThroughCut {
                    node, tool, report, ..
                }
                | NativeOperation::Passage { node, tool, report } => {
                    let index = self.origin[node.0 as usize];
                    // Authored passages are reported as passages, however
                    // many there are and however they were cut.
                    if let Node::SubtractParallelPassages { .. } = &self.request[index] {
                        let report = PassagesReport::Lone(report.clone());
                        let tools = core::slice::from_ref(tool);
                        evidence
                            .operations
                            .extend(self.passages(index, tools, report));
                        continue;
                    }
                    let (point, feature) = match &self.request[index] {
                        Node::ThroughBore { point, feature, .. }
                        | Node::SubtractThroughCylinder { point, feature, .. } => {
                            (*point, feature.clone())
                        }
                        _ => (column(tool.surface().frame(), 3), None),
                    };
                    evidence.reports.push(AuthoredMachining {
                        report: report.clone(),
                        point,
                        direction: column(tool.surface().frame(), 2),
                        radius: tool_radius(tool),
                        feature,
                    });
                }
                NativeOperation::Passages {
                    node,
                    tools,
                    report,
                } => {
                    let index = self.origin[node.0 as usize];
                    let report = PassagesReport::Joint(report.clone());
                    evidence
                        .operations
                        .extend(self.passages(index, tools, report));
                }
                NativeOperation::Bore { node, tool, report } => {
                    let index = self.origin[node.0 as usize];
                    let Node::SubtractBore {
                        base,
                        entry,
                        feature,
                        ..
                    } = &self.request[index]
                    else {
                        continue;
                    };
                    evidence.operations.push(AuthoredSolidOperation::Bore {
                        node: index,
                        base: *base,
                        entry: *entry,
                        direction: tool.direction(),
                        steps: tool.steps().to_vec(),
                        feature: feature.clone(),
                        report: report.clone(),
                    });
                }
                NativeOperation::PlaneCut { node, report, .. } => {
                    let index = self.origin[node.0 as usize];
                    let Node::IntersectHalfSpace {
                        base,
                        point,
                        normal,
                        feature,
                    } = &self.request[index]
                    else {
                        continue;
                    };
                    evidence.operations.push(AuthoredSolidOperation::HalfSpace {
                        node: index,
                        base: *base,
                        point: *point,
                        normal: *normal,
                        feature: feature.clone(),
                        report: report.clone(),
                    });
                }
                _ => {}
            }
        }
        Some(evidence)
    }

    /// The passages authoring node `index` asked for, cut by `tools` as
    /// `report` says, where it asked for passages.
    fn passages(
        &self,
        index: usize,
        tools: &[CylinderTool],
        report: PassagesReport,
    ) -> Option<AuthoredSolidOperation> {
        let Node::SubtractParallelPassages {
            base,
            tools: authored,
            feature,
            ..
        } = &self.request[index]
        else {
            return None;
        };
        // Normalized axes, whatever the authored lengths.
        let tools = authored
            .iter()
            .zip(tools)
            .map(|(input, tool)| InputCylinder {
                direction: column(tool.surface().frame(), 2),
                ..input.clone()
            })
            .collect();
        Some(AuthoredSolidOperation::Passages {
            node: index,
            base: *base,
            tools,
            feature: feature.clone(),
            report,
        })
    }

    /// A lowering refusal as a diagnostic naming the authoring node.
    fn lowering_error(&self, error: NativeLoweringError) -> Error {
        let message = error.to_string();
        let at = |node: NodeId| self.origin[node.0 as usize];
        match error {
            NativeLoweringError::Unsupported { node, .. } => {
                let index = at(node);
                Error::new(
                    "operation.unsupported",
                    self.request[index].operation(),
                    message,
                )
                .node(index)
            }
            NativeLoweringError::Unkept { node, .. } => {
                let index = at(node);
                Error::new("operation.unkept", self.request[index].operation(), message).node(index)
            }
            NativeLoweringError::Profile { node, .. }
            | NativeLoweringError::Extrusion { node, .. }
            | NativeLoweringError::Revolution { node, .. }
            | NativeLoweringError::Sweep { node, .. }
            | NativeLoweringError::Loft { node, .. }
            | NativeLoweringError::AxialFinish { node, .. } => {
                let request = &self.request[at(node)];
                Error::new(request.code("invalid"), request.operation(), message).node(at(node))
            }
            NativeLoweringError::FinishSelection { node, .. } => {
                Error::new("selection.missing", "solid.axialFinish", message).node(at(node))
            }
            NativeLoweringError::Depth { node, .. } => {
                Error::new("budget.depth", "document.build", message).node(at(node))
            }
            NativeLoweringError::Attachment { node, error } => {
                let code = match error {
                    WorkplaneError::EmptySelection => "selection.missing",
                    WorkplaneError::AmbiguousSelection => "selection.ambiguous",
                    _ => "workplane.invalid",
                };
                Error::new(code, "workplane", message).node(at(node))
            }
            NativeLoweringError::Boolean { node, error, .. } => {
                let index = at(node);
                let operation = self.request[index].operation();
                boolean_error(error, operation, message).node(index)
            }
            NativeLoweringError::PlaneCut { node, error } => {
                let index = at(node);
                let feature = match &self.request[index] {
                    Node::IntersectHalfSpace { feature, .. } => feature.clone(),
                    _ => None,
                };
                halfspace_error(error, feature).node(index)
            }
            NativeLoweringError::Empty { node } => {
                let index = at(node);
                let (code, operation) = match &self.request[index] {
                    Node::IntersectHalfSpace { .. } => {
                        ("halfspace.empty", "solid.intersectHalfSpace")
                    }
                    request => (request.code("empty"), request.operation()),
                };
                Error::new(
                    code,
                    operation,
                    "The exact result is empty; authored document parts require positive geometry",
                )
                .node(index)
            }
            NativeLoweringError::Bore { node, error } => {
                let index = at(node);
                let feature = self.request[index].feature();
                bore_error(error, feature).node(index)
            }
            NativeLoweringError::Passages { node, error } => {
                let index = at(node);
                let request = &self.request[index];
                passages_error(error, request).node(index)
            }
            _ => Error::new("document.invalid", "document.build", message),
        }
    }
}

/// Whether an authored clearance is positive and finite.
fn clear(separation: f64) -> bool {
    separation.is_finite() && separation > 0.0
}

fn len_u32(value: usize) -> u32 {
    u32::try_from(value).expect("authoring tables are bounded")
}

fn column(frame: Placement3, k: usize) -> [f64; 3] {
    frame.rows.map(|row| row[k])
}

impl Node {
    /// The SDK operation this node authors.
    fn operation(&self) -> &'static str {
        match self {
            Self::Union { .. } => "solid.union",
            Self::Intersect { .. } => "solid.intersect",
            Self::Subtract { .. } => "solid.subtract",
            Self::IntersectHalfSpace { .. } => "solid.intersectHalfSpace",
            Self::SphericalCap { .. } => "solid.sphericalCap",
            Self::SubtractParallelPassages { .. } => "solid.subtractParallelPassages",
            Self::SubtractBore { .. } => "solid.subtractBore",
            Self::SubtractThroughCylinder { .. } => "solid.subtractThroughCylinder",
            Self::ThroughBore { .. } => "solid.throughBore",
            Self::Sweep { .. } => "solid.sweep",
            Self::Loft { .. } => "solid.loft",
            Self::AxialFinish { .. } => "solid.axialFinish",
            Self::Extrude { .. } => "solid.extrude",
            Self::Revolve { .. } => "solid.revolve",
            Self::Pocket { .. } => "solid.pocket",
            Self::OnFace { .. } => "workplane.extrude",
        }
    }

    /// The SDK diagnostic code for this node's `kind` of refusal.
    fn code(&self, kind: &'static str) -> &'static str {
        match (self, kind) {
            (Self::Extrude { .. } | Self::OnFace { .. }, "invalid") => "extrude.invalid",
            (Self::Revolve { .. }, "invalid") => "revolve.invalid",
            (Self::SphericalCap { .. }, "invalid") => "revolve.cap.invalid",
            (Self::Sweep { .. }, "invalid") => "sweep.invalid",
            (Self::Loft { .. }, "invalid") => "loft.invalid",
            (Self::Pocket { .. }, "invalid") => "pocket.invalid",
            (Self::AxialFinish { .. }, "invalid") => "finish.invalid",
            (Self::Union { .. } | Self::Intersect { .. } | Self::Subtract { .. }, "empty") => {
                "boolean.empty"
            }
            (_, "empty") => "operation.empty",
            _ => "operation.invalid",
        }
    }

    fn feature(&self) -> Option<String> {
        match self {
            Self::IntersectHalfSpace { feature, .. }
            | Self::SubtractParallelPassages { feature, .. }
            | Self::SubtractBore { feature, .. }
            | Self::SubtractThroughCylinder { feature, .. }
            | Self::ThroughBore { feature, .. } => feature.clone(),
            _ => None,
        }
    }
}

fn operand(value: Operand) -> &'static str {
    match value {
        Operand::Left => "left",
        Operand::Right => "right",
    }
}

fn boolean_error(error: NativeBooleanError, operation: &'static str, message: String) -> Error {
    match error {
        NativeBooleanError::Orientation => {
            let mut diagnostic = Error::new(
                "boolean.frameMismatch",
                operation,
                "Boolean operands must have the same axes, each possibly reversed; different translations are supported",
            );
            diagnostic.context_mut().operand = Some("right");
            diagnostic
        }
        NativeBooleanError::Empty => Error::new(
            "boolean.empty",
            operation,
            "The exact result is empty; authored document parts require positive geometry",
        ),
        NativeBooleanError::Machining(error) => machining_error(error, operation, None),
        NativeBooleanError::Rectilinear(error) => rectilinear_error(error, operation),
        _ => Error::new("boolean.numericLimit", operation, message),
    }
}

fn rectilinear_error(error: RectilinearError, operation: &'static str) -> Error {
    let code = match &error {
        RectilinearError::InvalidPolicy => "boolean.policy",
        RectilinearError::Boundary { .. } => "boolean.boundary",
        RectilinearError::OpenInput { .. } => "boolean.openInput",
        RectilinearError::UnsupportedFace { .. } => "boolean.unsupportedFace",
        RectilinearError::PlaneSpacing { .. } => "boolean.planeSpacing",
        RectilinearError::CellBudget { .. } => "boolean.cellBudget",
        RectilinearError::FaceTestBudget { .. } => "boolean.faceTestBudget",
        RectilinearError::InvalidMaterial { .. } => "boolean.invalidMaterial",
        RectilinearError::NonManifoldInput { .. } | RectilinearError::NonManifold => {
            "boolean.nonManifold"
        }
        _ => "boolean.numericLimit",
    };
    let mut diagnostic = Error::new(code, operation, error.to_string());
    let context = diagnostic.context_mut();
    match error {
        RectilinearError::Boundary {
            operand: source, ..
        } => context.operand = source.map(operand),
        RectilinearError::OpenInput { operand: source }
        | RectilinearError::NonManifoldInput { operand: source } => {
            context.operand = Some(operand(source));
        }
        RectilinearError::UnsupportedFace {
            operand: source,
            face,
            reason,
        } => {
            context.operand = Some(operand(source));
            context.face = Some(face.0);
            face_refusal(context, reason);
        }
        RectilinearError::InvalidMaterial {
            operand: source,
            cell,
        } => {
            context.operand = Some(operand(source));
            context.cell = Some(cell);
        }
        RectilinearError::CellBudget { required, maximum }
        | RectilinearError::FaceTestBudget { required, maximum } => {
            context.required = required;
            context.maximum = Some(maximum);
        }
        RectilinearError::PlaneSpacing { axis, required, .. } => {
            context.axis = Some(axis);
            context.minimum_separation = Some(required);
        }
        _ => {}
    }
    diagnostic
}

fn face_refusal(context: &mut crate::ErrorContext, reason: FaceRefusal) {
    use FaceRefusal as R;
    context.face_reason = Some(match reason {
        R::NonPlanar => "nonPlanar",
        R::ObliquePlane { .. } => "obliquePlane",
        R::PlaneBasis { axis } => {
            context.axis = Some(axis);
            "planeBasis"
        }
        R::ShortLoop { loop_id, .. }
        | R::IndeterminateArea { loop_id }
        | R::WrongWinding { loop_id }
        | R::NonSimpleLoop { loop_id }
        | R::HoleOutside { loop_id } => {
            context.boundary_loop = Some(loop_id.0);
            match reason {
                R::ShortLoop { .. } => "shortLoop",
                R::IndeterminateArea { .. } => "indeterminateArea",
                R::WrongWinding { .. } => "wrongWinding",
                R::NonSimpleLoop { .. } => "nonSimpleLoop",
                _ => "holeOutside",
            }
        }
        R::LoopContact { loops } | R::NestedHoles { loops } => {
            context.boundary_loop = Some(loops[0].0);
            context.other_loop = Some(loops[1].0);
            if matches!(reason, R::LoopContact { .. }) {
                "loopContact"
            } else {
                "nestedHoles"
            }
        }
        R::NonLinearEdge { edge } | R::NonAxialEdge { edge } => {
            context.edge = Some(edge.0);
            if matches!(reason, R::NonLinearEdge { .. }) {
                "nonLinearEdge"
            } else {
                "nonAxialEdge"
            }
        }
        R::Projection { vertex } | R::OutsideDomain { vertex, .. } => {
            context.vertex = Some(vertex.0);
            if matches!(reason, R::Projection { .. }) {
                "projection"
            } else {
                "outsideDomain"
            }
        }
        R::LineDirection { edge, axis, .. } => {
            context.edge = Some(edge.0);
            context.axis = Some(axis);
            "lineDirection"
        }
        R::VertexOffLine {
            vertex,
            axis,
            expected,
            actual,
            ..
        }
        | R::VertexOffPlane {
            vertex,
            axis,
            expected,
            actual,
        } => {
            context.vertex = Some(vertex.0);
            context.axis = Some(axis);
            context.expected_coordinate = Some(expected);
            context.actual_coordinate = Some(actual);
            if let R::VertexOffLine { edge, .. } = reason {
                context.edge = Some(edge.0);
                "vertexOffLine"
            } else {
                "vertexOffPlane"
            }
        }
        _ => return,
    });
}

fn halfspace_error(error: ClipError, feature: Option<String>) -> Error {
    let code = match &error {
        ClipError::InvalidPolicy => "halfspace.policy",
        ClipError::Boundary(_) => "halfspace.boundary",
        ClipError::OpenBoundary => "halfspace.openBoundary",
        ClipError::DisconnectedShell => "halfspace.disconnectedShell",
        ClipError::UnsupportedFace { .. } => "halfspace.unsupportedFace",
        ClipError::Nonconvex { .. } => "halfspace.nonconvex",
        ClipError::NearVertex { .. } => "halfspace.nearVertex",
        ClipError::Geometry(_) => "halfspace.input",
        _ => "halfspace.numericLimit",
    };
    let mut diagnostic = Error::new(code, "solid.intersectHalfSpace", error.to_string());
    let context = diagnostic.context_mut();
    context.feature = feature;
    match error {
        ClipError::UnsupportedFace { face } => context.face = Some(face.0),
        ClipError::Nonconvex {
            face,
            vertex,
            distance,
        } => {
            context.face = Some(face.0);
            context.vertex = Some(vertex.0);
            context.clearance = Some(distance);
        }
        ClipError::NearVertex {
            vertex,
            distance,
            required,
        } => {
            context.vertex = Some(vertex.0);
            context.clearance = Some(distance);
            context.required_clearance = Some(required);
        }
        _ => {}
    }
    diagnostic
}

/// A machining refusal for `operation`; a through bore keeps its own codes.
fn machining_error(
    error: MachiningError,
    operation: &'static str,
    feature: Option<String>,
) -> Error {
    let bore = operation == "solid.throughBore";
    let code = match (&error, bore) {
        (MachiningError::Clearance { .. }, true) => "bore.clearance",
        (MachiningError::Section(SectionError::NearParallel { .. }), true) => "bore.nearParallel",
        (MachiningError::InvalidPolicy, true) => "bore.policy",
        (MachiningError::Geometry(_), true) => "bore.input",
        (_, true) => "bore.invalid",
        (MachiningError::InvalidPolicy, false) => "machining.policy",
        (MachiningError::OpenBoundary, false) => "machining.openBoundary",
        (MachiningError::UnsupportedFace { .. }, false) => "machining.unsupportedFace",
        (MachiningError::Clearance { .. }, false) => "machining.clearance",
        (MachiningError::ExitCount { .. }, false) => "machining.exitCount",
        (MachiningError::NumericLimit, false) => "machining.numericLimit",
        (MachiningError::Geometry(_), false) => "machining.tool",
        (MachiningError::Section(SectionError::NearParallel { .. }), false) => {
            "machining.nearParallel"
        }
        _ => "machining.invalid",
    };
    let mut diagnostic = Error::new(code, operation, error.to_string());
    let context = diagnostic.context_mut();
    context.feature = feature;
    match error {
        MachiningError::UnsupportedFace { face } => context.face = Some(face.0),
        MachiningError::Clearance {
            face,
            bound,
            required,
        } => {
            context.face = Some(face.0);
            context.clearance = Some(bound);
            context.required_clearance = Some(required);
        }
        MachiningError::Section(SectionError::NearParallel { axis_dot, minimum }) => {
            context.axis_dot = Some(axis_dot);
            context.minimum_axis_dot = Some(minimum);
        }
        _ => {}
    }
    diagnostic
}

fn bore_error(error: BoreError, feature: Option<String>) -> Error {
    const OPERATION: &str = "solid.subtractBore";
    let code = match &error {
        BoreError::StepCount { .. } => "bore.stepCount",
        BoreError::InvalidStep { .. } => "bore.invalidStep",
        BoreError::Entry { .. } => "bore.entry",
        BoreError::DepthClearance { .. } => "bore.depthClearance",
        BoreError::Machining(error) => {
            return machining_error(error.clone(), OPERATION, feature);
        }
    };
    let mut diagnostic = Error::new(code, OPERATION, error.to_string());
    let context = diagnostic.context_mut();
    context.feature = feature;
    match error {
        BoreError::StepCount { found, maximum } => {
            context.required = Some(found);
            context.maximum = Some(maximum);
        }
        BoreError::InvalidStep { step } => context.step = Some(step),
        BoreError::Entry {
            face,
            distance,
            allowed,
        } => {
            context.face = Some(face.0);
            context.entry_distance = Some(distance);
            context.allowed_entry_distance = Some(allowed);
        }
        BoreError::DepthClearance {
            step,
            bound,
            required,
        } => {
            context.step = Some(step);
            context.clearance = Some(bound);
            context.required_clearance = Some(required);
        }
        _ => (),
    }
    diagnostic
}

/// A passage refusal: a lone through cylinder's as its machining's, and
/// several's as the joint cut's.
fn passages_error(error: PassageError, request: &Node) -> Error {
    let operation = request.operation();
    let feature = request.feature();
    // A lone cylinder's refusals are a through cut's.
    if !matches!(request, Node::SubtractParallelPassages { .. })
        && let PassageError::Machining(error) = error
    {
        return machining_error(error, operation, feature);
    }
    let code = match &error {
        PassageError::ToolCount { .. } => "passages.toolCount",
        PassageError::Tool { .. } => "passages.tool",
        PassageError::Axis { .. } => "passages.axis",
        PassageError::Exits { .. } => "passages.exits",
        PassageError::Contact { .. } => "passages.contact",
        PassageError::Junction => "passages.junction",
        PassageError::EnclosedIsland => "passages.enclosedIsland",
        _ => "passages.invalid",
    };
    let mut diagnostic = Error::new(code, operation, error.to_string());
    let context = diagnostic.context_mut();
    context.feature = feature;
    match error {
        PassageError::ToolCount { found } => {
            context.required = Some(found);
            context.maximum = Some(32);
        }
        PassageError::Axis { tool } | PassageError::Exits { tool } => context.tool = Some(tool),
        PassageError::Tool { tool, error } => {
            context.tool = Some(tool);
            match error {
                MachiningError::UnsupportedFace { face } => context.face = Some(face.0),
                MachiningError::Clearance {
                    face,
                    bound,
                    required,
                } => {
                    context.face = Some(face.0);
                    context.clearance = Some(bound);
                    context.required_clearance = Some(required);
                }
                _ => (),
            }
        }
        PassageError::Contact {
            left,
            right,
            bound,
            required,
        } => {
            context.left_tool = Some(left);
            context.right_tool = Some(right);
            context.clearance = Some(bound);
            context.required_clearance = Some(required);
        }
        _ => (),
    }
    diagnostic
}

/// A cylinder tool's radius.
fn tool_radius(tool: &CylinderTool) -> f64 {
    match tool.surface() {
        exedra_analytic::geometry::Surface::Cylinder(cylinder) => cylinder.radius(),
        _ => unreachable!("a cylinder tool is a cylinder"),
    }
}
