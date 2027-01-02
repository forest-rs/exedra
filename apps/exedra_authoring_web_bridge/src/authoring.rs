// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Bounded acyclic authoring requests, built as constructive recipes.
//!
//! Profile and path expressions are evaluated here; solid nodes become
//! recipe nodes, and each root is lowered natively by `exedra_compile`.

use crate::{CornerLocation, Error};
use alloc::{
    collections::{BTreeMap, BTreeSet},
    format,
    string::{String, ToString},
    vec::Vec,
};
use exedra_analytic::revolve::{Revolution, SphericalCapError};
use exedra_compile::NativeSource;
use exedra_constructive::{
    builders,
    path::PathCursor3,
    profile::{Loop2, Profile2, Seg2},
};
use exedra_curves::profile::{
    CornerError, CornerSelectionError, CornerTreatment, LoopRef, Profile as SharedProfile,
    ProfilePolicy, SegTag, SegmentRef,
};
use exedra_math::Placement3;
use serde::Deserialize;

#[path = "recipe.rs"]
mod recipe;

const UNNAMED: SegTag = SegTag(u32::MAX);
const MAX_PROFILES: usize = 256;
const MAX_NODES: usize = 256;
const MAX_ROOTS: usize = 64;
const MAX_DEPTH: u16 = 64;

#[derive(Copy, Clone, Debug, Deserialize, serde::Serialize)]
pub(crate) enum Units {
    #[serde(rename = "mm")]
    Millimetre,
    #[serde(rename = "m")]
    Metre,
}
#[derive(Copy, Clone, Debug, Deserialize)]
#[serde(rename_all = "camelCase")]
pub(crate) enum InputEnd {
    Start,
    End,
}
#[derive(Debug, Deserialize)]
#[serde(tag = "kind", rename_all = "camelCase", deny_unknown_fields)]
enum ProfileNode {
    Corners {
        profile: u32,
        at: Vec<[f64; 2]>,
        tolerance: Option<f64>,
        treatment: FinishKind,
        size: f64,
        feature: Option<String>,
    },
    Polygon {
        points: Vec<[f64; 2]>,
    },
    Loop {
        segments: Vec<ProfileSegment>,
    },
    Rectangle {
        width: f64,
        height: f64,
    },
    RoundedRectangle {
        width: f64,
        height: f64,
        radius: f64,
    },
    Circle {
        radius: f64,
    },
    Slot {
        length: f64,
        radius: f64,
    },
    Tagged {
        profile: u32,
        name: String,
    },
    Translated {
        profile: u32,
        offset: [f64; 2],
    },
    Cutouts {
        profile: u32,
        template: u32,
        positions: Vec<[f64; 2]>,
    },
}
#[derive(Debug, Deserialize)]
#[serde(tag = "kind", rename_all = "camelCase", deny_unknown_fields)]
enum ProfileSegment {
    Line {
        to: [f64; 2],
        feature: Option<String>,
    },
    Arc {
        to: [f64; 2],
        center: [f64; 2],
        clockwise: bool,
        feature: Option<String>,
    },
}
impl ProfileSegment {
    fn feature(&self) -> Option<&str> {
        match self {
            Self::Line { feature, .. } | Self::Arc { feature, .. } => feature.as_deref(),
        }
    }
    fn lower(&self, labels: &BTreeMap<String, SegTag>) -> exedra_curves::profile::Segment {
        let tag = self
            .feature()
            .and_then(|name| labels.get(name))
            .copied()
            .unwrap_or(UNNAMED);
        match self {
            Self::Line { to, .. } => exedra_curves::profile::Segment::line(*to),
            Self::Arc {
                to,
                center,
                clockwise,
                ..
            } => exedra_curves::profile::Segment::arc_centered(*to, *center, *clockwise),
        }
        .tagged(tag)
    }
}
#[derive(Debug, Deserialize)]
#[serde(tag = "kind", rename_all = "camelCase", deny_unknown_fields)]
enum FaceSelector {
    Floor { feature: String },
    Cap { end: InputEnd },
}
#[derive(Copy, Clone, Debug, Default, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub(crate) struct InputPlacement {
    #[serde(default)]
    translation: [f64; 3],
    #[serde(default, rename = "rotationXYZ")]
    rotation_xyz: [f64; 3],
}
impl InputPlacement {
    pub(crate) fn frame(self) -> Placement3 {
        let [x, y, z] = self.rotation_xyz;
        Placement3::euler_extrinsic_xyz_then_translate(x, y, z, self.translation)
    }
}
#[derive(Debug, Deserialize)]
#[serde(tag = "kind", rename_all = "camelCase", deny_unknown_fields)]
enum PathStep {
    LineTo {
        to: [f64; 3],
    },
    LineBy {
        offset: [f64; 3],
    },
    TangentArc {
        radius: f64,
        angle: f64,
        normal: [f64; 3],
    },
}
#[derive(Debug, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct InputPath {
    start: [f64; 3],
    tangent: [f64; 3],
    section_x: [f64; 3],
    steps: Vec<PathStep>,
}
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct LoftSection {
    profile: u32,
    placement: InputPlacement,
}
#[derive(Copy, Clone, Debug, Deserialize)]
#[serde(rename_all = "camelCase")]
enum FinishKind {
    Fillet,
    Chamfer,
}
#[derive(Debug, Deserialize)]
#[serde(tag = "kind", rename_all = "camelCase", deny_unknown_fields)]
enum Node {
    Union {
        base: u32,
        other: u32,
    },
    Intersect {
        base: u32,
        other: u32,
    },
    Subtract {
        base: u32,
        other: u32,
    },
    IntersectHalfSpace {
        base: u32,
        point: [f64; 3],
        normal: [f64; 3],
        feature: Option<String>,
    },
    SphericalCap {
        radius: f64,
        height: f64,
        #[serde(default)]
        placement: InputPlacement,
    },
    SubtractParallelPassages {
        base: u32,
        tools: Vec<InputCylinder>,
        separation: f64,
        feature: Option<String>,
    },
    SubtractBore {
        base: u32,
        entry: [f64; 3],
        direction: [f64; 3],
        steps: Vec<InputBoreStep>,
        separation: f64,
        feature: Option<String>,
    },
    SubtractThroughCylinder {
        base: u32,
        point: [f64; 3],
        direction: [f64; 3],
        radius: f64,
        separation: f64,
        feature: Option<String>,
    },

    ThroughBore {
        base: u32,
        point: [f64; 3],
        direction: [f64; 3],
        radius: f64,
        separation: f64,
        feature: Option<String>,
    },
    Sweep {
        profile: u32,
        path: u32,
        #[serde(default)]
        placement: InputPlacement,
    },
    Loft {
        sections: Vec<LoftSection>,
        #[serde(default)]
        placement: InputPlacement,
    },
    AxialFinish {
        base: u32,
        feature: String,
        treatment: FinishKind,
        size: f64,
        transition: String,
    },
    Extrude {
        profile: u32,
        height: f64,
        #[serde(default)]
        placement: InputPlacement,
    },
    Revolve {
        profile: u32,
        angle: f64,
        #[serde(default)]
        placement: InputPlacement,
    },
    Pocket {
        base: u32,
        profile: u32,
        end: InputEnd,
        depth: f64,
        at: [f64; 2],
    },
    OnFace {
        host: u32,
        face: FaceSelector,
        profile: u32,
        height: f64,
        offset: f64,
        at: [f64; 2],
    },
}
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct InputCylinder {
    pub point: [f64; 3],
    pub direction: [f64; 3],
    pub radius: f64,
}
#[derive(Clone, Debug, Deserialize)]
#[serde(untagged)]
pub(crate) enum InputBoreDepth {
    Finite(f64),
    Through(InputThrough),
}
#[derive(Clone, Debug, Deserialize)]
pub(crate) enum InputThrough {
    #[serde(rename = "through")]
    Through,
}
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct InputBoreStep {
    pub radius: f64,
    pub depth: InputBoreDepth,
}
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct Root {
    name: String,
    node: u32,
}
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct Request {
    units: Units,
    separation: f64,
    profiles: Vec<ProfileNode>,
    #[serde(default)]
    paths: Vec<InputPath>,
    nodes: Vec<Node>,
    roots: Vec<Root>,
}
#[derive(Clone, Debug)]
pub(crate) struct AuthoredMachining {
    pub report: exedra_analytic::machining::MachiningReport,
    pub point: [f64; 3],
    pub direction: [f64; 3],
    pub radius: f64,
    pub feature: Option<String>,
}
#[derive(Clone, Debug)]
pub(crate) enum AuthoredSolidOperation {
    Passages {
        node: usize,
        base: u32,
        tools: Vec<InputCylinder>,
        feature: Option<String>,
        report: PassagesReport,
    },
    Bore {
        node: usize,
        base: u32,
        entry: [f64; 3],
        direction: [f64; 3],
        steps: Vec<exedra_analytic::machining::BoreStep>,
        feature: Option<String>,
        report: exedra_analytic::machining::BoreReport,
    },
    Rectilinear {
        node: usize,
        left: u32,
        right: u32,
        report: exedra_analytic::rectilinear::RectilinearReport,
    },
    HalfSpace {
        node: usize,
        base: u32,
        point: [f64; 3],
        normal: [f64; 3],
        feature: Option<String>,
        report: exedra_analytic::halfspace::ClipReport,
    },
}
/// What cutting authored parallel passages did: one is cut through alone,
/// which also leaves exits oblique to it, and several together.
#[derive(Clone, Debug)]
pub(crate) enum PassagesReport {
    Lone(exedra_analytic::machining::MachiningReport),
    Joint(exedra_analytic::machining::PassageReport),
}
#[derive(Clone, Debug)]
pub(crate) struct MachiningEvidence {
    pub reports: Vec<AuthoredMachining>,
    pub operations: Vec<AuthoredSolidOperation>,
    pub integrals: Option<[f64; 2]>,
}
#[derive(Debug)]
pub(crate) struct Built {
    pub units: Units,
    pub separation: f64,
    pub parts: Vec<recipe::BuiltPart>,
    pub names: BTreeMap<u32, String>,
}
/// An evaluated authored profile, with its feature tag.
#[derive(Debug)]
struct AuthoredProfile {
    geometry: SharedProfile,
    feature: Option<SegTag>,
}
fn label(value: &str) -> bool {
    !value.trim().is_empty() && value.len() <= 128
}
fn corner_location(profile: &SharedProfile, reference: SegmentRef) -> Option<CornerLocation> {
    let (boundary, hole, loop_) = match reference.loop_ref {
        LoopRef::Outer => ("outer", None, profile.outer()),
        LoopRef::Hole(index) => ("hole", Some(index), profile.holes().get(index)?),
    };
    Some(CornerLocation {
        boundary,
        hole,
        segment: reference.segment,
        point: loop_.segments().get(reference.segment)?.to,
    })
}
fn corner_selection_error(
    profile: &SharedProfile,
    error: CornerSelectionError,
    index: usize,
) -> Error {
    let code = match &error {
        CornerSelectionError::Input { .. } => "profile.corner.selectionInput",
        CornerSelectionError::Missing { .. } => "profile.corner.missing",
        CornerSelectionError::Ambiguous { .. } => "profile.corner.ambiguous",
        _ => "profile.corner.selection",
    };
    let mut diagnostic = Error::new(code, "profile.corners", error.to_string()).profile(index);
    match error {
        CornerSelectionError::Input {
            point,
            max_distance,
        }
        | CornerSelectionError::Missing {
            point,
            max_distance,
        }
        | CornerSelectionError::Ambiguous {
            point,
            max_distance,
            ..
        } => {
            let context = diagnostic.context_mut();
            context.corner_point = point.iter().all(|x| x.is_finite()).then_some(point);
            context.corner_tolerance = max_distance.is_finite().then_some(max_distance);
        }
        _ => {}
    }
    if let CornerSelectionError::Ambiguous { matches, .. } = error {
        diagnostic.context_mut().corner_candidates = Some(
            matches
                .into_iter()
                .filter_map(|r| corner_location(profile, r))
                .collect(),
        );
    }
    diagnostic
}
fn corner_treatment_error(
    profile: &SharedProfile,
    error: CornerError,
    index: usize,
    size: f64,
    feature: Option<String>,
) -> Error {
    let code = match &error {
        CornerError::InvalidSize { .. } => "profile.corner.size",
        CornerError::UnknownCorner { .. } => "profile.corner.missing",
        CornerError::RepeatedCorner { .. } => "profile.corner.repeated",
        CornerError::SmoothCorner { .. } => "profile.corner.smooth",
        CornerError::UnsupportedCorner { .. } => "profile.corner.unsupportedJunction",
        CornerError::OverlappingTrims { requested, .. } if !requested.is_finite() => {
            "profile.corner.numericLimit"
        }
        CornerError::OverlappingTrims { .. } => "profile.corner.overlap",
        CornerError::Loop(_) => "profile.corner.numericLimit",
        CornerError::Input(_) => "profile.corner.input",
        CornerError::Output(_) => "profile.corner.output",
        _ => "profile.corner.invalid",
    };
    let mut diagnostic = Error::new(code, "profile.corners", error.to_string()).profile(index);
    let context = diagnostic.context_mut();
    context.feature = feature;
    context.requested_size = size.is_finite().then_some(size);
    match error {
        CornerError::UnknownCorner { corner }
        | CornerError::RepeatedCorner { corner }
        | CornerError::SmoothCorner { corner }
        | CornerError::UnsupportedCorner { corner, .. } => {
            context.corner = corner_location(profile, corner);
        }
        CornerError::OverlappingTrims {
            segment,
            length,
            requested,
            min_separation,
        } => {
            context.corner = corner_location(profile, segment);
            context.segment_length = length.is_finite().then_some(length);
            context.requested_trim = requested.is_finite().then_some(requested);
            context.minimum_separation = min_separation.is_finite().then_some(min_separation);
        }
        _ => {}
    }
    diagnostic
}

fn spherical_cap_error(error: SphericalCapError, index: usize, radius: f64, height: f64) -> Error {
    let code = match &error {
        SphericalCapError::Radius { .. } => "revolve.cap.radius",
        SphericalCapError::Height { .. } => "revolve.cap.height",
        SphericalCapError::HeightResolution { .. } => "revolve.cap.heightResolution",
        SphericalCapError::RimResolution { .. } => "revolve.cap.rimResolution",
        SphericalCapError::Loop(_) | SphericalCapError::Profile(_) => "revolve.cap.profile",
        SphericalCapError::Revolution(_) => "revolve.cap.invalid",
    };
    let mut diagnostic = Error::new(code, "solid.sphericalCap", error.to_string()).node(index);
    let context = diagnostic.context_mut();
    context.radius = radius.is_finite().then_some(radius);
    context.height = height.is_finite().then_some(height);
    match error {
        SphericalCapError::HeightResolution { axis_offset, .. } => {
            context.axis_offset = axis_offset.is_finite().then_some(axis_offset);
        }
        SphericalCapError::RimResolution { rim_radius, .. } => {
            context.rim_radius = rim_radius.is_finite().then_some(rim_radius);
        }
        _ => {}
    }
    diagnostic
}

/// The native-segment work a document's builds may do, together.
const NATIVE_WORK: usize = 8192;

fn native_work_error() -> Error {
    Error::new(
        "budget.nativeSegments",
        "document.validate",
        "Construction exceeds the 8192 transient native-segment work budget",
    )
}

impl Request {
    fn validate(&self) -> Result<BTreeMap<String, SegTag>, Error> {
        if !self.separation.is_finite() || self.separation <= 0.0 {
            return Err(Error::new(
                "policy.separation",
                "document.validate",
                "Profile separation must be positive and finite",
            ));
        }
        if self.profiles.len() > MAX_PROFILES
            || self.nodes.len() > MAX_NODES
            || self.roots.is_empty()
            || self.roots.len() > MAX_ROOTS
        {
            return Err(Error::new(
                "budget.graph",
                "document.validate",
                "A document supports 256 profiles, 256 operations and 1–64 roots",
            ));
        }
        if self.paths.len() > 256
            || self
                .paths
                .iter()
                .any(|p| p.steps.is_empty() || p.steps.len() > 128)
        {
            return Err(Error::new(
                "budget.path",
                "document.validate",
                "A document supports 256 paths of 1–128 steps",
            ));
        }
        let mut labels = BTreeSet::new();
        let mut depths = Vec::with_capacity(self.profiles.len());
        let mut counts: Vec<usize> = Vec::with_capacity(self.profiles.len());
        let mut profile_work = 0_usize;
        for (i, p) in self.profiles.iter().enumerate() {
            let mut depth = 1;
            let mut dependency = |id: u32| -> Result<(), Error> {
                if id as usize >= i {
                    return Err(Error::new(
                        "graph.profileReference",
                        "document.validate",
                        "Profile references must point to earlier profiles",
                    )
                    .profile(i));
                }
                depth = depth.max(depths[id as usize] + 1);
                Ok(())
            };
            match p {
                ProfileNode::Tagged { profile, name } => {
                    dependency(*profile)?;
                    if !label(name) {
                        return Err(Error::new(
                            "input.name",
                            "document.validate",
                            "Feature names must contain text and fit in 128 UTF-8 bytes",
                        )
                        .profile(i));
                    }
                    labels.insert(name.clone());
                }
                ProfileNode::Translated { profile, .. } => dependency(*profile)?,
                ProfileNode::Loop { segments } => {
                    for segment in segments {
                        if let Some(feature) = segment.feature() {
                            if !label(feature) {
                                return Err(Error::new("input.name","document.validate","Segment feature names must contain text and fit in 128 UTF-8 bytes").profile(i));
                            }
                            labels.insert(feature.to_string());
                        }
                    }
                }
                ProfileNode::Corners {
                    profile,
                    at,
                    feature,
                    ..
                } => {
                    dependency(*profile)?;
                    if at.is_empty() || at.len() > 4096 {
                        return Err(Error::new(
                            "budget.corners",
                            "document.validate",
                            "Select 1–4096 profile corners",
                        )
                        .profile(i));
                    }
                    if let Some(feature) = feature {
                        if !label(feature) {
                            return Err(Error::new(
                                "input.name",
                                "document.validate",
                                "Corner feature names must contain text and fit in 128 UTF-8 bytes",
                            )
                            .profile(i));
                        }
                        labels.insert(feature.clone());
                    }
                }
                ProfileNode::Cutouts {
                    profile,
                    template,
                    positions,
                } => {
                    dependency(*profile)?;
                    dependency(*template)?;
                    if positions.len() > 1024 {
                        return Err(Error::new(
                            "budget.cutouts",
                            "document.validate",
                            "At most 1024 cutout placements are allowed",
                        )
                        .profile(i));
                    }
                }
                _ => {}
            }
            if depth > MAX_DEPTH {
                return Err(Error::new(
                    "budget.depth",
                    "document.validate",
                    "Profile depth exceeds 64 operations",
                )
                .profile(i));
            }
            let count = match p {
                ProfileNode::Rectangle { .. } | ProfileNode::Slot { .. } => 4,
                ProfileNode::RoundedRectangle { .. } => 8,
                ProfileNode::Circle { .. } => 2,
                ProfileNode::Polygon { points } => points.len(),
                ProfileNode::Loop { segments } => segments.len(),
                ProfileNode::Tagged { profile, .. } | ProfileNode::Translated { profile, .. } => {
                    counts[*profile as usize]
                }
                ProfileNode::Corners { profile, at, .. } => {
                    counts[*profile as usize].saturating_add(at.len())
                }
                ProfileNode::Cutouts {
                    profile,
                    template,
                    positions,
                } => counts[*profile as usize]
                    .saturating_add(counts[*template as usize].saturating_mul(positions.len())),
            };
            profile_work = profile_work.saturating_add(count);
            if count > 4096 || profile_work > 16384 {
                return Err(Error::new(
                    "budget.profileSegments",
                    "document.validate",
                    "Profile descriptions exceed the segment work budget",
                )
                .profile(i));
            }
            counts.push(count);
            depths.push(depth);
        }
        let mut own: Vec<usize> = Vec::with_capacity(self.nodes.len());
        // The work of every native build, each node built once whatever
        // asks for it.
        let mut native_work = 0_usize;
        let mut built = BTreeSet::new();
        let mut depths: Vec<u16> = Vec::with_capacity(self.nodes.len());
        for (i, node) in self.nodes.iter().enumerate() {
            let (profile_ids, parent, multiplier): (Vec<u32>, Option<u32>, usize) = match node {
                Node::SphericalCap { .. } => (Vec::new(), None, 1),
                Node::Union { base, other }
                | Node::Intersect { base, other }
                | Node::Subtract { base, other } => {
                    if *other as usize >= i {
                        return Err(Error::new(
                            "graph.nodeReference",
                            "document.validate",
                            "Boolean operands must reference earlier nodes",
                        )
                        .node(i));
                    }
                    (Vec::new(), Some(*base), 1)
                }
                Node::IntersectHalfSpace { base, feature, .. } => {
                    if let Some(feature) = feature {
                        if !label(feature) {
                            return Err(Error::new("input.name","document.validate","Halfspace feature names must contain text and fit in 128 UTF-8 bytes").node(i));
                        }
                        labels.insert(feature.clone());
                    }
                    (Vec::new(), Some(*base), 1)
                }
                Node::Extrude { profile, .. } | Node::Revolve { profile, .. } => {
                    (alloc::vec![*profile], None, 1)
                }
                Node::Sweep { profile, path, .. } => {
                    let path = self.paths.get(*path as usize).ok_or_else(|| {
                        Error::new(
                            "graph.pathReference",
                            "document.validate",
                            "Sweep path is outside the path table",
                        )
                        .node(i)
                    })?;
                    (alloc::vec![*profile], None, path.steps.len())
                }
                Node::Loft { sections, .. } => {
                    if !(2..=64).contains(&sections.len()) {
                        return Err(Error::new(
                            "budget.sections",
                            "document.validate",
                            "A loft needs 2–64 corresponding sections",
                        )
                        .node(i));
                    }
                    (sections.iter().map(|s| s.profile).collect(), None, 1)
                }
                Node::ThroughBore { base, feature, .. }
                | Node::SubtractThroughCylinder { base, feature, .. }
                | Node::SubtractBore { base, feature, .. }
                | Node::SubtractParallelPassages { base, feature, .. } => {
                    if let Some(feature) = feature {
                        if !label(feature) {
                            return Err(Error::new(
                                "input.name",
                                "document.validate",
                                "Bore feature names must contain text and fit in 128 UTF-8 bytes",
                            )
                            .node(i));
                        }
                        labels.insert(feature.clone());
                    }
                    (Vec::new(), Some(*base), 1)
                }
                Node::AxialFinish {
                    base,
                    feature,
                    transition,
                    ..
                } => {
                    if !label(feature) || !label(transition) {
                        return Err(Error::new(
                            "input.name",
                            "document.validate",
                            "Finish feature names must contain text and fit in 128 UTF-8 bytes",
                        )
                        .node(i));
                    }
                    labels.insert(transition.clone());
                    (Vec::new(), Some(*base), 1)
                }
                Node::Pocket { profile, base, .. } => (alloc::vec![*profile], Some(*base), 1),
                Node::OnFace { profile, host, .. } => (alloc::vec![*profile], Some(*host), 1),
            };
            if profile_ids
                .iter()
                .any(|id| *id as usize >= self.profiles.len())
            {
                return Err(Error::new(
                    "graph.profileReference",
                    "document.validate",
                    "Operation profile is outside the profile table",
                )
                .node(i));
            }
            let depth = if let Some(parent) = parent {
                if parent as usize >= i {
                    return Err(Error::new(
                        "graph.nodeReference",
                        "document.validate",
                        "Operation references must point to earlier nodes",
                    )
                    .node(i));
                }
                (if let Node::Union { other, .. }
                | Node::Intersect { other, .. }
                | Node::Subtract { other, .. } = node
                {
                    depths[parent as usize].max(depths[*other as usize])
                } else {
                    depths[parent as usize]
                }) + 1
            } else {
                1
            };
            if depth > MAX_DEPTH {
                return Err(Error::new(
                    "budget.depth",
                    "document.validate",
                    "Construction depth exceeds 64 operations",
                )
                .node(i));
            }
            // Every node built does some work, if only to combine or cut.
            let count = profile_ids
                .iter()
                .fold(0_usize, |sum, id| sum.saturating_add(counts[*id as usize]))
                .saturating_mul(multiplier)
                .saturating_add(if matches!(node, Node::SphericalCap { .. }) {
                    3
                } else {
                    0
                })
                .max(1);
            let count = count.saturating_add(if let Node::SubtractBore { steps, .. } = node {
                if steps.len() > 256 {
                    return Err(Error::new(
                        "budget.boreSteps",
                        "document.validate",
                        "A bore supports at most 256 portions",
                    )
                    .node(i));
                }
                steps.len().saturating_mul(4)
            } else {
                0
            });
            let count =
                count.saturating_add(if let Node::SubtractParallelPassages { tools, .. } = node {
                    if tools.len() > 32 {
                        return Err(Error::new(
                            "budget.passageTools",
                            "document.validate",
                            "At most 32 parallel tools are supported",
                        )
                        .node(i));
                    }
                    tools.len().saturating_mul(tools.len()).saturating_mul(8)
                } else {
                    0
                });
            // A node's own work, without its operands' or its host's.
            if count > NATIVE_WORK {
                return Err(native_work_error().node(i));
            }
            // A face's host is built to find its plane.
            if let Node::OnFace { host, .. } = node
                && built.insert(*host)
                && !self.charge(*host, &own, &mut native_work)
            {
                return Err(native_work_error().node(i));
            }
            own.push(count);
            depths.push(depth);
        }
        let mut roots = BTreeSet::new();
        for root in &self.roots {
            if !label(&root.name)
                || !roots.insert(&root.name)
                || root.node as usize >= self.nodes.len()
            {
                return Err(Error::new(
                    "graph.root",
                    "document.validate",
                    "Root names must be unique and reference existing operations",
                ));
            }
            if built.insert(root.node) && !self.charge(root.node, &own, &mut native_work) {
                return Err(native_work_error().node(root.node as usize));
            }
        }
        Ok(labels
            .into_iter()
            .enumerate()
            .map(|(i, name)| (name, SegTag(u32::try_from(i + 1).expect("bounded labels"))))
            .collect())
    }

    /// Adds to `work` the work of building node `root` natively, given
    /// each node's `own`, and whether it is within the budget.
    ///
    /// Lowering builds a subtree several nodes share once at each depth it
    /// is reached at, so each such subtree counts once for each such depth,
    /// however many paths reach it there: operands and the bases of cuts,
    /// bores and passages one level deeper, as is the host a face stands
    /// on. A pocket or finish is not such a subtree: it is built with the
    /// extrusion it is cut from, which is built again for each, and each
    /// pocket or finish rebuilds the extrusion's whole boundary, those
    /// before it included, so a chain of them counts every rebuild each
    /// time it is reached. A pocket adds its outline to the boundary; a
    /// finish may add a side at every corner of the profile it finishes,
    /// so it counts the profile again, and the profile twice over after.
    /// The budget counts boundary segments built: a Boolean counts one, and
    /// its arrangement is bounded instead by its own caps on cells and face
    /// tests, which no segment count bounds. Every node costs some work, so this stops after
    /// as many steps as the budget allows.
    fn charge(&self, root: u32, own: &[usize], work: &mut usize) -> bool {
        let mut reached = BTreeSet::new();
        let mut pending = alloc::vec![(root, 0_u16)];
        while let Some((subtree, depth)) = pending.pop() {
            if !reached.insert((subtree, depth)) {
                continue;
            }
            // The pockets and finishes down to what they are cut from,
            // outermost first, and what that is.
            let mut chain = Vec::new();
            let mut node = subtree;
            while let Node::Pocket { base, .. } | Node::AxialFinish { base, .. } =
                &self.nodes[node as usize]
            {
                chain.push(node);
                node = *base;
            }
            match &self.nodes[node as usize] {
                Node::Union { base, other }
                | Node::Intersect { base, other }
                | Node::Subtract { base, other } => {
                    pending.extend([(*base, depth + 1), (*other, depth + 1)]);
                }
                Node::IntersectHalfSpace { base, .. }
                | Node::ThroughBore { base, .. }
                | Node::SubtractThroughCylinder { base, .. }
                | Node::SubtractBore { base, .. }
                | Node::SubtractParallelPassages { base, .. }
                | Node::OnFace { host: base, .. } => pending.push((*base, depth + 1)),
                Node::Pocket { .. }
                | Node::AxialFinish { .. }
                | Node::Extrude { .. }
                | Node::Revolve { .. }
                | Node::SphericalCap { .. }
                | Node::Sweep { .. }
                | Node::Loft { .. } => {}
            }
            // The solid built once, then rebuilt for each, innermost first:
            // a pocket adds its outline; a finish may add a side at every
            // corner of the profile it finishes.
            let mut profile = own[node as usize];
            let mut boundary = profile;
            *work = work.saturating_add(boundary);
            for &rebuilt in chain.iter().rev() {
                if let Node::AxialFinish { .. } = &self.nodes[rebuilt as usize] {
                    boundary = boundary.saturating_add(profile);
                    profile = profile.saturating_mul(2);
                } else {
                    boundary = boundary.saturating_add(own[rebuilt as usize]);
                }
                *work = work.saturating_add(boundary);
                if *work > NATIVE_WORK {
                    return false;
                }
            }
            if *work > NATIVE_WORK {
                return false;
            }
        }
        true
    }

    pub(crate) fn build(self) -> Result<Built, Error> {
        let labels = self.validate()?;
        let policy = ProfilePolicy::new(self.separation);
        let mut profiles: Vec<AuthoredProfile> = Vec::with_capacity(self.profiles.len());
        for (i, node) in self.profiles.into_iter().enumerate() {
            let failure = |message: String| {
                Error::new("profile.invalid", "profile.build", message).profile(i)
            };
            let mut feature = None;
            let canonical = |profile: Profile2| {
                profile
                    .to_profile(&policy)
                    .map(|p| p.tagged(UNNAMED))
                    .map_err(|e| failure(e.to_string()))
            };
            let geometry = match node {
                ProfileNode::Polygon { points } => canonical(
                    Profile2::new(
                        Loop2::new(
                            points
                                .into_iter()
                                .map(|p| Seg2::line((p[0], p[1])))
                                .collect(),
                        )
                        .map_err(|e| failure(e.to_string()))?,
                        Vec::new(),
                    )
                    .map_err(|e| failure(e.to_string()))?,
                )?,
                ProfileNode::Loop { segments } => {
                    let lowered = segments
                        .iter()
                        .map(|segment| segment.lower(&labels))
                        .collect();
                    let boundary = exedra_curves::profile::Loop::new(lowered).map_err(|error| {
                        if let exedra_curves::profile::LoopError::InvalidArc { segment } = error {
                            let current = segments[segment].lower(&labels);
                            let from = segments[(segment + segments.len() - 1) % segments.len()]
                                .lower(&labels)
                                .to;
                            let error = exedra_curves::profile::Arc::resolve(
                                from,
                                current.to,
                                &current.curve,
                            )
                            .expect_err("invalid arc");
                            let code = match error {
                                exedra_curves::profile::ArcError::EndpointRadii { .. } => {
                                    "profile.arc.endpointRadii"
                                }
                                exedra_curves::profile::ArcError::NumericLimit => {
                                    "profile.arc.numericLimit"
                                }
                                _ => "profile.arc.input",
                            };
                            let mut diagnostic =
                                Error::new(code, "profile.loop", error.to_string()).profile(i);
                            diagnostic.context_mut().segment = Some(segment);
                            if let exedra_curves::profile::ArcError::EndpointRadii {
                                start_radius,
                                end_radius,
                                roundoff_bound,
                            } = error
                            {
                                diagnostic.context_mut().start_radius = Some(start_radius);
                                diagnostic.context_mut().end_radius = Some(end_radius);
                                diagnostic.context_mut().radius_roundoff_bound =
                                    Some(roundoff_bound);
                            }
                            if let Some(tag) = current.tag {
                                diagnostic.context_mut().feature = labels
                                    .iter()
                                    .find(|(_, v)| **v == tag)
                                    .map(|(name, _)| name.clone());
                            }
                            diagnostic
                        } else {
                            failure(error.to_string())
                        }
                    })?;
                    SharedProfile::new(boundary, Vec::new(), &policy)
                        .map_err(|error| failure(error.to_string()))?
                }
                ProfileNode::Rectangle { width, height } => canonical(
                    builders::rect_centered(width, height).map_err(|e| failure(e.to_string()))?,
                )?,
                ProfileNode::RoundedRectangle {
                    width,
                    height,
                    radius,
                } => canonical(
                    builders::rounded_rect_centered(width, height, radius)
                        .map_err(|e| failure(e.to_string()))?,
                )?,
                ProfileNode::Circle { radius } => {
                    canonical(builders::circle(radius).map_err(|e| failure(e.to_string()))?)?
                }
                ProfileNode::Slot { length, radius } => canonical(
                    builders::slot_centered(length, radius).map_err(|e| failure(e.to_string()))?,
                )?,
                ProfileNode::Tagged { profile, name } => {
                    feature = Some(labels[&name]);
                    profiles[profile as usize]
                        .geometry
                        .clone()
                        .tagged(labels[&name])
                }
                ProfileNode::Translated { profile, offset } => {
                    feature = profiles[profile as usize].feature;
                    profiles[profile as usize]
                        .geometry
                        .translated(offset, &policy)
                        .map_err(|e| failure(e.to_string()))?
                }
                ProfileNode::Corners {
                    profile,
                    at,
                    tolerance,
                    treatment,
                    size,
                    feature: transition,
                } => {
                    let source = &profiles[profile as usize].geometry;
                    feature = profiles[profile as usize].feature;
                    let tolerance = tolerance.unwrap_or(self.separation);
                    let mut selected = Vec::with_capacity(at.len());
                    for point in at {
                        selected.push(
                            source
                                .corner_at(point, tolerance)
                                .map_err(|e| corner_selection_error(source, e, i))?
                                .segment,
                        );
                    }
                    let mut treatment = match treatment {
                        FinishKind::Fillet => CornerTreatment::fillet(size),
                        FinishKind::Chamfer => CornerTreatment::chamfer(size),
                    };
                    if let Some(name) = &transition {
                        treatment = treatment.tagged(labels[name]);
                    }
                    source
                        .with_corners(selected, treatment, &policy)
                        .map_err(|e| corner_treatment_error(source, e, i, size, transition))?
                        .profile
                }
                ProfileNode::Cutouts {
                    profile,
                    template,
                    positions,
                } => {
                    let parent = &profiles[profile as usize].geometry;
                    let template = &profiles[template as usize].geometry;
                    if !template.holes().is_empty() {
                        return Err(failure("Cutout templates must have no holes".into()));
                    }
                    let mut holes = parent.holes().to_vec();
                    for offset in positions {
                        holes.push(
                            template
                                .outer()
                                .translated(offset)
                                .map_err(|e| failure(e.to_string()))?
                                .reversed(),
                        );
                    }
                    SharedProfile::new(parent.outer().clone(), holes, &policy)
                        .map_err(|e| failure(e.to_string()))?
                }
            };
            profiles.push(AuthoredProfile { geometry, feature });
        }
        let paths = self
            .paths
            .into_iter()
            .enumerate()
            .map(|(i, path)| {
                let mut cursor = PathCursor3::new(path.start, path.tangent);
                for step in path.steps {
                    cursor = match step {
                        PathStep::LineTo { to } => cursor.line_to(to),
                        PathStep::LineBy { offset } => cursor.line_by(offset),
                        PathStep::TangentArc {
                            radius,
                            angle,
                            normal,
                        } => cursor.tangent_arc(radius, angle, normal),
                    };
                }
                cursor
                    .finish(path.section_x)
                    .map_err(|e| Error::new("sweep.path", "path.build", format!("Path {i}: {e}")))
            })
            .collect::<Result<Vec<_>, _>>()?;
        let parts = recipe::build(
            &self.nodes,
            &self.roots,
            &profiles,
            &paths,
            &labels,
            self.separation,
        )?;
        Ok(Built {
            units: self.units,
            separation: self.separation,
            parts,
            names: labels
                .into_iter()
                .map(|(name, tag)| (tag.0, name))
                .collect(),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use exedra_compile::NativeGeometryRef;
    fn set_operation_request(kind: &str, translation: [f64; 3]) -> serde_json::Value {
        serde_json::json!({"units":"mm","separation":1e-9,
            "profiles":[{"kind":"rectangle","width":10.,"height":10.},{"kind":"tagged","profile":0,"name":"left"},{"kind":"tagged","profile":0,"name":"right"}],
            "nodes":[{"kind":"extrude","profile":1,"height":10.},{"kind":"extrude","profile":2,"height":10.,"placement":{"translation":translation}},{"kind":kind,"base":0,"other":1}],
            "roots":[{"name":"result","node":2}]})
    }
    #[test]
    fn rectilinear_graph_reports_exact_integrals_tags_and_local_history() {
        for (kind, volume, area) in [
            ("union", 1500., 800.),
            ("intersect", 500., 400.),
            ("subtract", 500., 400.),
        ] {
            let request: Request =
                serde_json::from_value(set_operation_request(kind, [5., 0., 0.])).unwrap();
            let built = request.build().unwrap();
            let evidence = &built.parts[0].evidence.as_ref().unwrap();
            assert_eq!(evidence.integrals, Some([volume, area]));
            let AuthoredSolidOperation::Rectilinear {
                node,
                left,
                right,
                report,
            } = &evidence.operations[0]
            else {
                panic!("Boolean report")
            };
            assert_eq!((*node, *left, *right), (2, 0, 1));
            assert_eq!(report.material_components, 1);
            assert_eq!(report.cavities, 0);
            let body = built.parts[0].source.geometry().to_body();
            for (face, sources) in body.faces().iter().zip(&report.face_sources) {
                let expected: BTreeSet<_> = sources
                    .iter()
                    .filter(|source| source.face.index() >= 2)
                    .map(|source| match source.operand {
                        exedra_analytic::rectilinear::Operand::Left => SegTag(1),
                        exedra_analytic::rectilinear::Operand::Right => SegTag(2),
                    })
                    .collect();
                assert_eq!(face.role.iter().copied().collect::<BTreeSet<_>>(), expected);
            }
        }
    }
    #[test]
    fn shared_rotated_placement_is_applied_once_after_local_boolean() {
        let mut value = set_operation_request("union", [0., 0., 0.]);
        value["nodes"][0]["placement"] =
            serde_json::json!({"translation":[20.,30.,40.],"rotationXYZ":[0.,0.,0.7]});
        value["nodes"][1]["placement"] =
            serde_json::json!({"translation":[20.,30.,45.],"rotationXYZ":[0.,0.,0.7]});
        let built = serde_json::from_value::<Request>(value)
            .unwrap()
            .build()
            .unwrap();
        assert_eq!(
            built.parts[0].evidence.as_ref().unwrap().integrals,
            Some([1500., 800.])
        );
        let frame = built.parts[0].source.geometry().frame();
        assert_eq!(frame.rows.map(|row| row[3]), [20., 30., 40.]);
        let body = built.parts[0].source.geometry().to_body();
        assert_eq!(
            body.vertices()
                .iter()
                .map(|point| point[2])
                .fold(f64::NEG_INFINITY, f64::max),
            15.
        );
    }
    #[test]
    fn boolean_frames_empty_results_and_curve_refusals_are_explicit() {
        let mut value = set_operation_request("union", [5., 0., 0.]);
        value["nodes"][1]["placement"]["rotationXYZ"] =
            serde_json::json!([0., 0., core::f64::consts::FRAC_PI_2]);
        let error = serde_json::from_value::<Request>(value)
            .unwrap()
            .build()
            .unwrap_err();
        assert_eq!(error.code, "boolean.frameMismatch");
        assert_eq!(error.context.unwrap().operand, Some("right"));
        let error =
            serde_json::from_value::<Request>(set_operation_request("intersect", [20., 0., 0.]))
                .unwrap()
                .build()
                .unwrap_err();
        assert_eq!(error.code, "boolean.empty");
        assert_eq!(error.operation, "solid.intersect");
        let mut value = set_operation_request("union", [0., 0., 0.]);
        value["profiles"][0] = serde_json::json!({"kind":"circle","radius":5.});
        let error = serde_json::from_value::<Request>(value)
            .unwrap()
            .build()
            .unwrap_err();
        assert_eq!(error.code, "boolean.unsupportedFace");
        let diagnostic = serde_json::to_value(error).unwrap();
        assert!(diagnostic["face"].is_number());
        assert_eq!(diagnostic["operand"], "left");
        assert_eq!(diagnostic["faceReason"], "shortLoop");
        assert!(diagnostic["loop"].is_number());
    }
    #[test]
    fn halfspace_graph_preserves_source_tags_and_labels_the_new_cap() {
        let mut value = set_operation_request("union", [5., 0., 0.]);
        value["nodes"][2] = serde_json::json!({"kind":"intersectHalfSpace","base":0,"point":[0.,0.,5.],"normal":[0.,0.,1.],"feature":"cut"});
        let built = serde_json::from_value::<Request>(value.clone())
            .unwrap()
            .build()
            .unwrap();
        let evidence = &built.parts[0].evidence.as_ref().unwrap();
        assert_eq!(evidence.integrals, None);
        let AuthoredSolidOperation::HalfSpace { report, .. } = &evidence.operations[0] else {
            panic!("halfspace report")
        };
        assert_eq!(
            report.outcome,
            exedra_analytic::halfspace::ClipOutcome::Clipped
        );
        let body = built.parts[0].source.geometry().to_body();
        let cap = report.cap.unwrap();
        assert_eq!(body.faces()[cap.index()].role, alloc::vec![SegTag(1)]);
        for face in &report.faces {
            if let Some(result) = face.result {
                assert_eq!(
                    body.faces()[result.index()].role,
                    if face.source.index() >= 2 {
                        alloc::vec![SegTag(2)]
                    } else {
                        Vec::new()
                    }
                );
            }
        }
        value["nodes"][2]["point"] = serde_json::json!([0., 0., -1.]);
        assert_eq!(
            serde_json::from_value::<Request>(value)
                .unwrap()
                .build()
                .unwrap_err()
                .code,
            "halfspace.empty"
        );
    }
    #[test]
    fn spherical_caps_preserve_dimensions_and_remain_native_revolutions() {
        let input = |radius, height| serde_json::json!({"units":"mm","separation":1e-9,"profiles":[],"nodes":[{"kind":"sphericalCap","radius":radius,"height":height}],"roots":[{"name":"dome","node":0}]});
        let mut failures = Vec::new();
        let cases = [(25.0, 0.25), (25.0, 12.0), (25.0, 40.0)]
            .into_iter()
            .chain([2.0_f64, 25.0, 60.0].into_iter().flat_map(|radius| {
                [0.5, radius / 2.0, radius, 1.5 * radius, 2.0 * radius]
                    .into_iter()
                    .map(move |height| (radius, height))
            }));
        for (radius, height) in cases {
            let request: Request = serde_json::from_value(input(radius, height)).unwrap();
            let built = match request.build() {
                Ok(built) => built,
                Err(error) => {
                    failures.push((radius, height, error));
                    continue;
                }
            };
            let NativeGeometryRef::Revolution(cap) = built.parts[0].source.geometry() else {
                panic!("cap is an ordinary native revolution")
            };
            assert!(cap.body().is_closed());
            let volume = core::f64::consts::PI * height * height * (radius - height / 3.0);
            assert!((cap.volume() - volume).abs() <= volume * 2e-12);
            assert_eq!(cap.profile().bounds()[0][1], 0.0);
            assert!((cap.profile().bounds()[1][1] - height).abs() < 1e-12);
        }
        assert!(
            failures.is_empty(),
            "valid native cap refusals: {failures:?}"
        );
        for (height, code, offset) in [
            (51.0, "revolve.cap.height", None),
            (1e-20, "revolve.cap.heightResolution", Some(25.0)),
        ] {
            let request: Request = serde_json::from_value(input(25.0, height)).unwrap();
            let error = request.build().unwrap_err();
            assert_eq!(error.code, code);
            let context = error.context.unwrap();
            assert_eq!(context.node, Some(0));
            assert_eq!(context.radius, Some(25.0));
            assert_eq!(context.height, Some(height));
            assert_eq!(context.axis_offset, offset);
        }
    }
    fn request(nodes: serde_json::Value) -> Request {
        serde_json::from_value(serde_json::json!({"units":"mm","separation":1e-6,"profiles":[{"kind":"rectangle","width":40,"height":30}],"nodes":nodes,"roots":[{"name":"panel","node":0}]})).unwrap()
    }
    #[test]
    fn centered_curve_profile_lowers_once_with_native_tags_and_typed_radial_refusal() {
        let input = |end_y| {
            serde_json::json!({
                "units":"mm","separation":1e-6,
                "profiles":[{"kind":"loop","segments":[
                    {"kind":"line","to":[3,0]}, {"kind":"line","to":[4,0]},
                    {"kind":"arc","to":[3,end_y],"center":[3,0],"clockwise":false,"feature":"rim"}
                ]}],
                "nodes":[{"kind":"extrude","profile":0,"height":2},{"kind":"revolve","profile":0,"angle":1.7}],
                "roots":[{"name":"plate","node":0},{"name":"turned","node":1}]
            })
        };
        let request: Request = serde_json::from_value(input(1.0)).unwrap();
        let built = request.build().unwrap();
        assert_eq!(built.parts.len(), 2);
        let tag = SegTag(
            *built
                .names
                .iter()
                .find(|(_, name)| name.as_str() == "rim")
                .unwrap()
                .0,
        );
        for source in built.parts.iter().map(|part| &part.source) {
            assert_eq!(
                source
                    .face_tags(match source.geometry() {
                        NativeGeometryRef::Extrusion(v) => v.faces_tagged(tag).next().unwrap().0,
                        NativeGeometryRef::Revolution(v) => v.faces_tagged(tag).next().unwrap(),
                        _ => panic!("expected authored family"),
                    })
                    .unwrap()
                    .collect::<Vec<_>>(),
                alloc::vec![tag]
            );
        }
        let bad: Request = serde_json::from_value(input(2.0)).unwrap();
        let error = bad.build().unwrap_err();
        assert_eq!(error.code, "profile.arc.endpointRadii");
        let context = error.context.unwrap();
        assert_eq!(context.profile, Some(0));
        assert_eq!(context.segment, Some(2));
        assert_eq!(context.feature.as_deref(), Some("rim"));
        assert_eq!(context.start_radius, Some(1.0));
        assert_eq!(context.end_radius, Some(2.0));
        assert!(context.radius_roundoff_bound.unwrap() < 1e-12);
    }
    #[test]
    fn graph_validation_precedes_geometry_work_and_refuses_cycles() {
        let value = request(
            serde_json::json!([{"kind":"pocket","base":0,"profile":0,"depth":1,"end":"end","at":[0,0]}]),
        );
        assert_eq!(value.validate().unwrap_err().code, "graph.nodeReference");
        let value = request(serde_json::json!([{"kind":"extrude","profile":9,"height":3}]));
        assert_eq!(value.validate().unwrap_err().code, "graph.profileReference");
    }
    #[test]
    fn native_build_preserves_exact_measures() {
        let built = request(serde_json::json!([{"kind":"extrude","profile":0,"height":3}]))
            .build()
            .unwrap();
        assert_eq!(
            built.parts[0].source.as_extrusion().unwrap().volume(),
            3600.0
        );
    }
    #[test]
    fn sweep_loft_and_named_finishes_lower_to_existing_native_constructors() {
        let value: Request=serde_json::from_value(serde_json::json!({
            "units":"mm","separation":1e-6,
            "profiles":[{"kind":"circle","radius":3},{"kind":"rectangle","width":20,"height":16},{"kind":"tagged","profile":1,"name":"body"}],
            "paths":[{"start":[0,0,0],"tangent":[0,1,0],"sectionX":[1,0,0],"steps":[{"kind":"lineBy","offset":[0,30,0]},{"kind":"tangentArc","radius":20,"angle":core::f64::consts::FRAC_PI_2,"normal":[0,0,1]}]}],
            "nodes":[
                {"kind":"sweep","profile":0,"path":0},
                {"kind":"loft","sections":[{"profile":2,"placement":{}},{"profile":2,"placement":{"translation":[3,0,30],"rotationXYZ":[0,0,0.15]}}]},
                {"kind":"extrude","profile":2,"height":12},
                {"kind":"axialFinish","base":2,"feature":"body","treatment":"fillet","size":2,"transition":"round"}
            ],
            "roots":[{"name":"rail","node":0},{"name":"loft","node":1},{"name":"finished","node":3}]
        })).unwrap();
        let built = value.build().unwrap();
        assert!(matches!(
            built.parts[0].source.geometry(),
            NativeGeometryRef::Sweep(_)
        ));
        assert!(matches!(
            built.parts[1].source.geometry(),
            NativeGeometryRef::Loft(_)
        ));
        assert!(matches!(
            built.parts[1].source.volume(),
            Err(exedra_compile::NativeMeasureError::Unavailable { .. })
        ));
        let solid = built.parts[2].source.as_extrusion().unwrap();
        let tag = built
            .names
            .iter()
            .find(|(_, name)| name.as_str() == "round")
            .unwrap()
            .0;
        assert_eq!(solid.faces_tagged(SegTag(*tag)).count(), 4);
    }
    #[test]
    fn path_and_section_budgets_precede_native_construction() {
        let mut value = request(serde_json::json!([{"kind":"sweep","profile":0,"path":9}]));
        assert_eq!(value.validate().unwrap_err().code, "graph.pathReference");
        value.nodes = alloc::vec![Node::Loft {
            sections: Vec::new(),
            placement: InputPlacement::default()
        }];
        assert_eq!(value.validate().unwrap_err().code, "budget.sections");
    }
    #[test]
    fn generic_cap_attachments_use_borrowed_native_frames_without_installing_transient_sources() {
        for (kind, origin) in [("sweep", [0.0, 20.5, 0.0]), ("loft", [0.0, 0.0, 20.5])] {
            let host = if kind == "sweep" {
                serde_json::json!({"kind":"sweep","profile":0,"path":0})
            } else {
                serde_json::json!({"kind":"loft","sections":[{"profile":0,"placement":{}},{"profile":0,"placement":{"translation":[0,0,20]}}]})
            };
            let value:Request=serde_json::from_value(serde_json::json!({"units":"mm","separation":1e-6,
                "profiles":[{"kind":"circle","radius":3},{"kind":"circle","radius":1}],
                "paths":[{"start":[0,0,0],"tangent":[0,1,0],"sectionX":[1,0,0],"steps":[{"kind":"lineBy","offset":[0,20,0]}]}],
                "nodes":[host,{"kind":"onFace","host":0,"face":{"kind":"cap","end":"end"},"profile":1,"height":5,"offset":0.5,"at":[0,0]}],
                "roots":[{"name":"attached","node":1}]
            })).unwrap();
            let built = value.build().unwrap();
            assert_eq!(built.parts.len(), 1);
            let part = built.parts[0].source.as_extrusion().unwrap();
            assert_eq!(part.frame().transform_point([0.0; 3]), origin);
            assert!((part.volume() - 5.0 * core::f64::consts::PI).abs() < 1e-12);
        }
        let value:Request=serde_json::from_value(serde_json::json!({"units":"mm","separation":1e-6,
            "profiles":[{"kind":"rectangle","width":4,"height":4},{"kind":"translated","profile":0,"offset":[10,2]}],
            "nodes":[{"kind":"revolve","profile":1,"angle":core::f64::consts::TAU},{"kind":"onFace","host":0,"face":{"kind":"cap","end":"end"},"profile":0,"height":2,"offset":0,"at":[0,0]}],
            "roots":[{"name":"attached","node":1}]
        })).unwrap();
        let error = value.build().unwrap_err();
        assert_eq!(error.code, "selection.missingCap");
        assert_eq!(error.context.as_ref().and_then(|c| c.node), Some(1));
    }
    fn corner_request(treatment: &str, size: f64, point: [f64; 2]) -> serde_json::Value {
        serde_json::json!({"units":"mm","separation":1e-6,
            "profiles":[
                {"kind":"polygon","points":[[7,0],[22,0],[22,5],[18,5],[18,30],[7,30]]},
                {"kind":"tagged","profile":0,"name":"body"},
                {"kind":"corners","profile":1,"at":[point],"treatment":treatment,"size":size,"feature":"shoulder"},
                {"kind":"translated","profile":2,"offset":[2,1]},
                {"kind":"rectangle","width":100,"height":100},
                {"kind":"cutouts","profile":4,"template":3,"positions":[[-20,-10],[5,-10]]}
            ],
            "paths":[{"start":[0,0,0],"tangent":[0,1,0],"sectionX":[1,0,0],"steps":[{"kind":"lineBy","offset":[0,20,0]}]}],
            "nodes":[
                {"kind":"extrude","profile":3,"height":5},
                {"kind":"revolve","profile":3,"angle":core::f64::consts::TAU},
                {"kind":"sweep","profile":3,"path":0},
                {"kind":"loft","sections":[{"profile":3,"placement":{}},{"profile":3,"placement":{"translation":[0,0,20]}}]},
                {"kind":"extrude","profile":5,"height":3}
            ],"roots":[{"name":"plate","node":0},{"name":"turn","node":1},{"name":"rail","node":2},{"name":"loft","node":3},{"name":"cutoutPlate","node":4}]
        })
    }
    #[test]
    fn one_treated_shared_profile_drives_all_native_families_and_placed_cutouts() {
        for treatment in ["fillet", "chamfer"] {
            let request: Request =
                serde_json::from_value(corner_request(treatment, 2.0, [18.0, 5.0])).unwrap();
            let built = request.build().unwrap();
            assert_eq!(built.parts.len(), 5);
            let area = 350.0
                + if treatment == "fillet" {
                    4.0 - core::f64::consts::PI
                } else {
                    2.0
                };
            assert!((built.parts[0].source.volume().unwrap() - 5.0 * area).abs() < 1e-8);
            assert!((built.parts[2].source.volume().unwrap() - 20.0 * area).abs() < 1e-8);
            assert!(
                (built.parts[4].source.volume().unwrap() - 3.0 * (10000.0 - 2.0 * area)).abs()
                    < 1e-8
            );
            for (native, surface) in
                built
                    .parts
                    .iter()
                    .map(|part| &part.source)
                    .take(4)
                    .zip(if treatment == "fillet" {
                        ["cylinder", "torus", "cylinder", "ruled"]
                    } else {
                        ["plane", "cone", "plane", "ruled"]
                    })
            {
                let metadata = crate::inspect::metadata(
                    native,
                    &built.names,
                    crate::inspect::FaceOrigins::default(),
                )
                .unwrap();
                let generated: Vec<_> = metadata["faces"]
                    .as_array()
                    .unwrap()
                    .iter()
                    .filter(|face| {
                        face["features"]
                            .as_array()
                            .unwrap()
                            .iter()
                            .any(|name| name == "shoulder")
                    })
                    .collect();
                assert_eq!(
                    generated.len(),
                    1,
                    "one selected corner yields one labelled transition"
                );
                assert_eq!(generated[0]["surface"], surface);
            }
            if treatment == "fillet" {
                let NativeGeometryRef::Revolution(turn) = built.parts[1].source.geometry() else {
                    panic!("native revolution")
                };
                let torus = turn
                    .body()
                    .faces()
                    .iter()
                    .find_map(|face| {
                        if let exedra_analytic::geometry::Surface::Torus(t) = &face.surface {
                            Some(t)
                        } else {
                            None
                        }
                    })
                    .unwrap();
                assert!((torus.major_radius() - 22.0).abs() < 1e-12);
                assert!((torus.minor_radius() - 2.0).abs() < 1e-12);
            }
        }
    }
    #[test]
    fn corner_refusals_keep_query_and_limiting_edge_evidence_without_nonfinite_json() {
        for (point, size, expected) in [
            ([18.0, 5.0], 5.0, "profile.corner.overlap"),
            ([99.0, 99.0], 1.0, "profile.corner.missing"),
            ([18.0, 5.0], 0.0, "profile.corner.size"),
            ([18.0, 5.0], 1e308, "profile.corner.overlap"),
        ] {
            let value: Request =
                serde_json::from_value(corner_request("fillet", size, point)).unwrap();
            let error = value.build().unwrap_err();
            let json = serde_json::to_value(error).unwrap();
            assert_eq!(json["code"], expected);
            assert_eq!(json["profile"], 2);
            assert_eq!(json["operation"], "profile.corners");
            if expected == "profile.corner.overlap" {
                assert!(json["segmentLength"].as_f64().unwrap().is_finite());
                assert!(json["requestedTrim"].as_f64().unwrap().is_finite());
                assert_eq!(json["feature"], "shoulder");
            }
        }
        let mut request = corner_request("fillet", 1.0, [18.0, 5.0]);
        request["profiles"][2]["tolerance"] = serde_json::json!(100);
        let request: Request = serde_json::from_value(request).unwrap();
        let json = serde_json::to_value(request.build().unwrap_err()).unwrap();
        assert_eq!(json["code"], "profile.corner.ambiguous");
        assert_eq!(json["cornerCandidates"].as_array().unwrap().len(), 2);
        let mut request = corner_request("fillet", 1e308, [22.0, 0.0]);
        request["profiles"][0]["points"] =
            serde_json::json!([[7, 0], [22, 0], [7.01, 0.001], [7, 30]]);
        let request: Request = serde_json::from_value(request).unwrap();
        let json = serde_json::to_value(request.build().unwrap_err()).unwrap();
        assert_eq!(json["code"], "profile.corner.numericLimit");
        assert!(
            json.get("requestedTrim").is_none(),
            "non-finite numeric evidence is absent, never number-typed null"
        );
        let mut request = corner_request("fillet", 1.0, [10.0, 0.0]);
        request["profiles"][0] = serde_json::json!({"kind":"circle","radius":10});
        let request: Request = serde_json::from_value(request).unwrap();
        assert_eq!(request.build().unwrap_err().code, "profile.corner.smooth");
        let mut request = corner_request("fillet", 1.0, [18.0, 5.0]);
        request["profiles"][2]["at"] = serde_json::json!([[18, 5], [18, 5]]);
        let request: Request = serde_json::from_value(request).unwrap();
        assert_eq!(request.build().unwrap_err().code, "profile.corner.repeated");
    }
    #[test]
    fn finishes_authored_over_pockets_treat_the_extrusion_beneath_them() {
        let request: Request = serde_json::from_value(serde_json::json!({
            "units":"mm","separation":1e-6,
            "profiles":[
                {"kind":"rectangle","width":20,"height":16},
                {"kind":"tagged","profile":0,"name":"body"},
                {"kind":"rectangle","width":4,"height":4},
                {"kind":"tagged","profile":2,"name":"recess"}
            ],
            "nodes":[
                {"kind":"extrude","profile":1,"height":12},
                {"kind":"pocket","base":0,"profile":3,"end":"end","depth":3,"at":[2,1]},
                {"kind":"axialFinish","base":1,"feature":"body","treatment":"chamfer","size":2,"transition":"bevel"},
                {"kind":"onFace","host":2,"face":{"kind":"floor","feature":"recess"},"profile":2,"height":1,"offset":0,"at":[2,1]}
            ],
            "roots":[{"name":"finished","node":2},{"name":"peg","node":3}]
        }))
        .unwrap();
        let built = request.build().unwrap();
        let finished = &built.parts[0].source;
        // Four corners lose 2 each, and the pocket 48.
        assert!((finished.volume().unwrap() - ((320.0 - 8.0) * 12.0 - 48.0)).abs() < 1e-9);
        let solid = finished.as_extrusion().unwrap();
        let bevel = built
            .names
            .iter()
            .find(|(_, name)| name.as_str() == "bevel")
            .unwrap()
            .0;
        assert_eq!(solid.faces_tagged(SegTag(*bevel)).count(), 4);
        // The peg stands on the pocket's floor, 3 below the top.
        let peg = built.parts[1].source.as_extrusion().unwrap();
        assert_eq!(peg.frame().transform_point([0.0; 3]), [2.0, 1.0, 9.0]);
    }
    #[test]
    fn face_mounted_extrusions_take_pockets_and_finishes() {
        let request: Request = serde_json::from_value(serde_json::json!({
            "units":"mm","separation":1e-6,
            "profiles":[
                {"kind":"rectangle","width":20,"height":16},
                {"kind":"rectangle","width":8,"height":6},
                {"kind":"tagged","profile":1,"name":"boss"},
                {"kind":"rectangle","width":2,"height":2},
                {"kind":"tagged","profile":3,"name":"socket"}
            ],
            "nodes":[
                {"kind":"extrude","profile":0,"height":4},
                {"kind":"onFace","host":0,"face":{"kind":"cap","end":"end"},"profile":2,"height":5,"offset":0,"at":[0,0]},
                {"kind":"pocket","base":1,"profile":4,"end":"end","depth":2,"at":[0,0]},
                {"kind":"axialFinish","base":2,"feature":"boss","treatment":"chamfer","size":1,"transition":"bevel"}
            ],
            "roots":[{"name":"boss","node":3}]
        }))
        .unwrap();
        let built = request.build().unwrap();
        let boss = &built.parts[0].source;
        // The boss, its corners chamfered by 1, less the socket.
        assert!((boss.volume().unwrap() - ((48.0 - 2.0) * 5.0 - 8.0)).abs() < 1e-9);
        assert_eq!(boss.frame().transform_point([0.0; 3]), [0.0, 0.0, 4.0]);
    }
    #[test]
    fn malformed_cuts_keep_their_operations_diagnostics() {
        let cut = |node: serde_json::Value| {
            let mut nodes =
                alloc::vec![serde_json::json!({"kind":"extrude","profile":0,"height":20})];
            nodes.push(node);
            let request: Request = serde_json::from_value(serde_json::json!({
                "units":"mm","separation":1e-6,
                "profiles":[{"kind":"rectangle","width":100,"height":70}],
                "nodes":nodes,"roots":[{"name":"part","node":1}]
            }))
            .unwrap();
            request.build().unwrap_err().code
        };
        let cylinder = |kind: &str, radius: f64, separation: f64| serde_json::json!({"kind":kind,"base":0,"point":[0,0,10],"direction":[0,0,1],"radius":radius,"separation":separation});
        assert_eq!(cut(cylinder("throughBore", -1.0, 1.0)), "bore.input");
        assert_eq!(cut(cylinder("throughBore", 5.0, 0.0)), "bore.policy");
        assert_eq!(
            cut(cylinder("subtractThroughCylinder", -1.0, 1.0)),
            "machining.tool"
        );
        assert_eq!(
            cut(cylinder("subtractThroughCylinder", 5.0, 0.0)),
            "machining.policy"
        );
        assert_eq!(
            cut(
                serde_json::json!({"kind":"intersectHalfSpace","base":0,"point":[0,0,5],"normal":[0,0,0]})
            ),
            "halfspace.input"
        );
        assert_eq!(
            cut(
                serde_json::json!({"kind":"subtractParallelPassages","base":0,"tools":[{"point":[0,0,0],"direction":[0,0,1],"radius":-1}],"separation":1})
            ),
            "passages.tool"
        );
    }
    /// A 20 x 16 x 4 block placed by `rotation` about X, Y and Z, and a
    /// 4 x 4 square extruded 5 from its end cap, combined by `kind`.
    fn boss_on_turned_block(rotation: [f64; 3], kind: &str) -> Result<Built, Error> {
        let request: Request = serde_json::from_value(serde_json::json!({
            "units":"mm","separation":1e-6,
            "profiles":[{"kind":"rectangle","width":20,"height":16},{"kind":"rectangle","width":4,"height":4}],
            "nodes":[
                {"kind":"extrude","profile":0,"height":4,"placement":{"translation":[1,2,3],"rotationXYZ":rotation}},
                {"kind":"onFace","host":0,"face":{"kind":"cap","end":"end"},"profile":1,"height":5,"offset":0,"at":[0,0]},
                {"kind":kind,"base":0,"other":1}
            ],
            "roots":[{"name":"part","node":2}]
        }))
        .unwrap();
        request.build()
    }
    #[test]
    fn bosses_on_turned_blocks_combine_with_them_exactly() {
        for rotation in [
            [0.0, 0.0, 0.0],
            [0.3, 0.0, 0.0],
            [0.7, 0.0, 0.0],
            [0.0, 0.0, 0.3],
            [0.2, 0.3, 0.4],
            [-1.1, 0.6, 2.9],
        ] {
            for (kind, volume) in [("union", 1280.0 + 80.0), ("subtract", 1280.0)] {
                let built = boss_on_turned_block(rotation, kind)
                    .unwrap_or_else(|error| panic!("{rotation:?} {kind}: {error:?}"));
                let measured = built.parts[0].source.volume().unwrap();
                assert!((measured - volume).abs() < 1e-9, "{rotation:?} {kind}");
            }
        }
    }
    #[test]
    fn operations_keep_the_local_coordinates_they_were_authored_in() {
        let far = 2.0_f64.powi(53);
        let build = |nodes: serde_json::Value| {
            let request: Request = serde_json::from_value(serde_json::json!({
                "units":"mm","separation":1e-6,
                "profiles":[{"kind":"rectangle","width":10,"height":10},{"kind":"circle","radius":1}],
                "nodes":nodes,"roots":[{"name":"part","node":nodes.as_array().unwrap().len() - 1}]
            }))
            .unwrap();
            request.build().unwrap().parts.remove(0)
        };
        // A block cut and drilled in its own coordinates, at a height a
        // world coordinate this far out cannot hold, is the same body
        // there as at the origin, in those coordinates.
        let machined = |translation: [f64; 3]| {
            let part = build(serde_json::json!([
                {"kind":"extrude","profile":0,"height":10,"placement":{"translation":translation}},
                {"kind":"intersectHalfSpace","base":0,"point":[0,0,5],"normal":[0,0,1]},
                {"kind":"subtractBore","base":1,"entry":[0,0,5],"direction":[0,0,-1],
                    "steps":[{"radius":2,"depth":1.5},{"radius":1,"depth":"through"}],"separation":1e-3}
            ]));
            assert_eq!(
                part.source.frame(),
                Placement3::translate(translation[0], translation[1], translation[2])
            );
            part.source.to_body().vertices().to_vec()
        };
        let near = machined([0.0; 3]);
        assert!(near.iter().any(|p| p[2] == 5.0));
        assert_eq!(machined([0.0, 0.0, far]), near);
        assert_eq!(machined([far, -far, far]), near);
        // So is a Boolean's result, in its first operand's coordinates, and
        // under a turn, the same body wherever the turned solid lies.
        let combined = |translation: [f64; 3], rotation: [f64; 3], offset: f64, kind: &str| {
            let other = [translation[0] + offset, translation[1], translation[2]];
            let part = build(serde_json::json!([
                {"kind":"extrude","profile":0,"height":10,"placement":{"translation":translation,"rotationXYZ":rotation}},
                {"kind":"extrude","profile":0,"height":10,"placement":{"translation":other,"rotationXYZ":rotation}},
                {"kind":kind,"base":0,"other":1},
                {"kind":"intersectHalfSpace","base":2,"point":[0,0,5],"normal":[0,0,1]},
                {"kind":"subtractBore","base":3,"entry":[0,0,5],"direction":[0,0,-1],
                    "steps":[{"radius":2,"depth":1.5},{"radius":1,"depth":"through"}],"separation":1e-3}
            ]));
            let frame = Placement3::euler_extrinsic_xyz_then_translate(
                rotation[0],
                rotation[1],
                rotation[2],
                translation,
            );
            assert_eq!(part.source.frame(), frame);
            part.source.to_body().vertices().to_vec()
        };
        let near = combined([0.0; 3], [0.0; 3], 0.0, "union");
        assert!(near.iter().any(|p| p[2] == 5.0));
        assert_eq!(combined([0.0, 0.0, far], [0.0; 3], 0.0, "union"), near);
        assert_eq!(combined([far, -far, far], [0.0; 3], 0.0, "union"), near);
        let near = combined([0.0; 3], [0.0; 3], 2.0, "intersect");
        assert_eq!(combined([0.0, 0.0, far], [0.0; 3], 2.0, "intersect"), near);
        let turned = [0.0, 0.0, 0.3];
        let near = combined([0.0; 3], turned, 0.0, "union");
        assert_eq!(combined([0.0, 0.0, far], turned, 0.0, "union"), near);
        assert_eq!(combined([far, -far, far], turned, 0.0, "union"), near);
        // A boss on a block's cap united with the block stands in the
        // boss's coordinates, which the block's face places, and is cut
        // through in them.
        let boss_first = |translation: [f64; 3], rotation: [f64; 3]| {
            let part = build(serde_json::json!([
                {"kind":"extrude","profile":0,"height":4,"placement":{"translation":translation,"rotationXYZ":rotation}},
                {"kind":"onFace","host":0,"face":{"kind":"cap","end":"end"},"profile":0,"height":5,"offset":0,"at":[0,0]},
                {"kind":"union","base":1,"other":0},
                {"kind":"subtractThroughCylinder","base":2,"point":[0,0,2.5],"direction":[1,0,0],"radius":1,"separation":1e-3}
            ]));
            part.source.to_body().vertices().to_vec()
        };
        let near = boss_first([0.0; 3], [0.0; 3]);
        assert!(near.contains(&[5.0, 1.0, 2.5]), "{near:?}");
        assert_eq!(boss_first([0.0, 0.0, far], [0.0; 3]), near);
        // On a block turned by no signed permutation, whose cap's frame
        // composed out to the world rounds.
        let near = boss_first([0.0; 3], [0.2, 0.3, 0.4]);
        assert_eq!(boss_first([far, -far, far], [0.2, 0.3, 0.4]), near);
        // A boss a long way across its host's face, at 2^53, united with
        // itself and cut a unit past its own origin.
        let part = build(serde_json::json!([
            {"kind":"extrude","profile":0,"height":1},
            {"kind":"onFace","host":0,"face":{"kind":"cap","end":"end"},"profile":0,"height":10,"offset":0,"at":[far,0]},
            {"kind":"union","base":1,"other":1},
            {"kind":"intersectHalfSpace","base":2,"point":[1,0,0],"normal":[1,0,0]}
        ]));
        let body = part.source.to_body();
        let kept = |p: &[f64; 3]| p[0];
        let reach = body
            .faces()
            .iter()
            .flat_map(|face| face.loops.iter())
            .flat_map(|id| body.loops()[id.index()].coedges.iter())
            .map(|coedge| body.edges()[coedge.edge.index()].start)
            .map(|vertex| kept(&body.vertices()[vertex.index()]))
            .fold(f64::NEG_INFINITY, f64::max);
        assert_eq!(reach, 1.0);
        // So is a boss on a far block's cap, cut at half its height, and
        // it stands on the cap exactly, to be united with the block.
        let part = build(serde_json::json!([
            {"kind":"extrude","profile":0,"height":4,"placement":{"translation":[0,0,far]}},
            {"kind":"onFace","host":0,"face":{"kind":"cap","end":"end"},"profile":0,"height":5,"offset":0,"at":[0,0]},
            {"kind":"intersectHalfSpace","base":1,"point":[0,0,2.5],"normal":[0,0,1]},
            {"kind":"union","base":0,"other":2}
        ]));
        assert_eq!(part.source.volume().unwrap(), 400.0 + 250.0);
    }
    #[test]
    fn operations_on_booleans_of_turned_solids_stay_exact() {
        let build = |nodes: serde_json::Value| {
            let root = nodes.as_array().unwrap().len() - 1;
            let request: Request = serde_json::from_value(serde_json::json!({
                "units":"mm","separation":1e-6,
                "profiles":[{"kind":"rectangle","width":10,"height":10}],
                "nodes":nodes,"roots":[{"name":"part","node":root}]
            }))
            .unwrap();
            request.build()
        };
        let cut = |base: u32| serde_json::json!({"kind":"intersectHalfSpace","base":base,"point":[0,0,2],"normal":[0,0,1]});
        let passages = |base: u32| {
            serde_json::json!({"kind":"subtractParallelPassages","base":base,"separation":0.001,"tools":[
                {"point":[-1.0,0.125,0.0],"direction":[0.0,0.0,1.0],"radius":0.25},
                {"point":[1.0,0.75,0.0],"direction":[0.0,0.0,1.0],"radius":0.25}]})
        };
        // Turned about X alone, about all three axes, and by Euler angles
        // with a quarter turn among them.
        let half = core::f64::consts::FRAC_PI_2;
        let cases = [
            ([0.0; 3], [0.2, 0.3, 0.4]),
            ([3.0, -2.0, 1.0], [0.3, 0.0, 0.0]),
            ([3.0, -2.0, 1.0], [0.2, 0.3, 0.4]),
            ([3.0, -2.0, 1.0], [half, 0.7, -1.1]),
        ];
        for (translation, turn) in cases {
            let block = serde_json::json!({"kind":"extrude","profile":0,"height":4,
                "placement":{"translation":translation,"rotationXYZ":turn}});
            let doubled = serde_json::json!({"kind":"union","base":0,"other":0});
            // A cut at the body's z = 2 makes a cap there exactly, and the
            // part stays exactly where the block was placed.
            let part = build(serde_json::json!([block, doubled, cut(1)])).unwrap();
            let [x, y, z] = turn;
            assert_eq!(
                part.parts[0].source.frame(),
                Placement3::euler_extrinsic_xyz_then_translate(x, y, z, translation),
                "{turn:?}"
            );
            let body = part.parts[0].source.to_body();
            assert!(
                body.vertices()
                    .iter()
                    .all(|p| [0.0, 2.0, 4.0].contains(&p[2])),
                "{turn:?}: {:?}",
                body.vertices()
            );
            // That cap takes passages, and the block again, as one cut
            // without the union does.
            let united = |base: u32| serde_json::json!({"kind":"union","base":base,"other":0});
            for then in [&passages as &dyn Fn(u32) -> serde_json::Value, &united] {
                let alone = build(serde_json::json!([block, cut(0), then(1)]));
                assert!(alone.is_ok(), "{turn:?}: {:?}", alone.err().map(|e| e.code));
                let result = build(serde_json::json!([block, doubled, cut(1), then(2)]));
                assert!(
                    result.is_ok(),
                    "{turn:?}: {:?}",
                    result.err().map(|e| e.code)
                );
            }
        }
    }
    #[test]
    fn passages_report_their_authoring_whatever_cuts_them() {
        // One passage is cut through alone, two together; either is the
        // authored passages operation, under its feature.
        for (tools, walls) in [
            (
                serde_json::json!([{"point":[0.,0.,0.],"direction":[0.,0.,1.],"radius":2.}]),
                1,
            ),
            (
                serde_json::json!([
                    {"point":[-3.,0.,0.],"direction":[0.,0.,1.],"radius":2.},
                    {"point":[3.,0.,0.],"direction":[0.,0.,1.],"radius":2.}
                ]),
                2,
            ),
        ] {
            let request: Request = serde_json::from_value(serde_json::json!({
                "units":"mm","separation":1e-6,
                "profiles":[{"kind":"rectangle","width":20,"height":16}],
                "nodes":[
                    {"kind":"extrude","profile":0,"height":4},
                    {"kind":"subtractParallelPassages","base":0,"tools":tools,"separation":1e-3,"feature":"hole"}
                ],
                "roots":[{"name":"part","node":1}]
            }))
            .unwrap();
            let mut session = crate::Session::new();
            let metadata: serde_json::Value =
                serde_json::from_str(&session.build(request).unwrap()).unwrap();
            let part = &metadata["parts"][0];
            assert!(part.get("machining").is_none(), "{part}");
            let operations = part["solidOperations"]["operations"].as_array().unwrap();
            let [passages] = &operations[..] else {
                panic!("{operations:?}")
            };
            assert_eq!(passages["kind"], "subtractParallelPassages");
            assert_eq!(passages["node"], 1);
            assert_eq!(passages["base"], 0);
            assert_eq!(passages["feature"], "hole");
            assert_eq!(passages["tools"], tools);
            assert_eq!(passages["walls"].as_array().unwrap().len(), walls);
            assert_eq!(passages["wallTools"].as_array().unwrap().len(), walls);
            assert_eq!(passages["openingComponents"], walls);
            let area = passages["removedSectionArea"].as_f64().unwrap();
            let volume = passages["removedVolume"].as_f64().unwrap();
            assert!((area - 4.0 * core::f64::consts::PI * walls as f64).abs() < 1e-9);
            assert!((volume - 4.0 * area).abs() < 1e-9);
        }
    }
    /// A small deterministic generator, xorshift64*.
    struct Rng(u64);
    impl Rng {
        fn next(&mut self) -> u64 {
            self.0 ^= self.0 >> 12;
            self.0 ^= self.0 << 25;
            self.0 ^= self.0 >> 27;
            self.0.wrapping_mul(0x2545_f491_4f6c_dd1d)
        }
        fn pick<T: Clone>(&mut self, items: &[T]) -> T {
            let index = self.next() % u64::try_from(items.len()).unwrap();
            items[usize::try_from(index).unwrap()].clone()
        }
        fn chance(&mut self, percent: u64) -> bool {
            self.next() % 100 < percent
        }
    }

    /// The authoring graph of one generated document, with each placed
    /// solid's translation moved by `offset`, which every one can hold.
    fn generated(seed: u64, offset: [f64; 3]) -> serde_json::Value {
        let mut rng = Rng(0x9e37_79b9_7f4a_7c15 ^ seed);
        let far = 2.0_f64.powi(40);
        let turns = [
            serde_json::json!([0.0, 0.0, 0.0]),
            serde_json::json!([0.0, 0.0, core::f64::consts::FRAC_PI_2]),
            serde_json::json!([core::f64::consts::FRAC_PI_2, 0.0, 0.0]),
            serde_json::json!([0.0, 0.0, 0.643_501_108_793_284_4]),
            serde_json::json!([0.2, 0.3, 0.4]),
        ];
        let shared = rng.pick(&turns);
        let mut nodes: Vec<serde_json::Value> = Vec::new();
        let extrude = |rng: &mut Rng| {
            let at: Vec<f64> = (0..3)
                .map(|axis| rng.pick(&[-4.0, -2.0, 0.0, 2.0, 4.0]) + offset[axis])
                .collect();
            let turn = if rng.chance(70) {
                shared.clone()
            } else {
                rng.pick(&turns)
            };
            serde_json::json!({"kind":"extrude","profile":rng.pick(&[0, 1]),"height":rng.pick(&[2.0, 4.0]),
                "placement":{"translation":at,"rotationXYZ":turn}})
        };
        nodes.push(extrude(&mut rng));
        let count = 2 + rng.next() % 6;
        for _ in 0..count {
            let k = rng.next() % u64::try_from(nodes.len()).unwrap();
            let other = rng.next() % u64::try_from(nodes.len()).unwrap();
            let node = match rng.next() % 9 {
                0 => extrude(&mut rng),
                1 | 2 => serde_json::json!({"kind":"onFace","host":k,
                    "face":{"kind":"cap","end":rng.pick(&["end", "start"])},
                    "profile":rng.pick(&[1, 3]),"height":rng.pick(&[1.0, 2.0]),"offset":0,
                    "at":if rng.chance(15) { [far, 0.0] } else { [rng.pick(&[-1.0, 0.0, 0.5]), 0.0] }}),
                3 | 4 => {
                    serde_json::json!({"kind":rng.pick(&["union", "intersect", "subtract"]),"base":k,"other":other})
                }
                5 => serde_json::json!({"kind":"intersectHalfSpace","base":k,
                    "point":[0.0, 0.0, rng.pick(&[0.5, 1.0, 1.5])],"normal":[0.0, 0.0, 1.0]}),
                6 => {
                    serde_json::json!({"kind":"subtractThroughCylinder","base":k,"point":[0.0, 0.0, 0.0],
                    "direction":[0.0, 0.0, 1.0],"radius":0.5,"separation":1e-3})
                }
                7 => serde_json::json!({"kind":"subtractBore","base":k,"entry":[0.0, 0.0, 0.0],
                    "direction":[0.0, 0.0, 1.0],"steps":[{"radius":0.5,"depth":"through"}],"separation":1e-3}),
                _ => {
                    serde_json::json!({"kind":"pocket","base":k,"profile":3,"end":"end","depth":0.5,"at":[0.0, 0.0]})
                }
            };
            nodes.push(node);
        }
        let root = nodes.len() - 1;
        serde_json::json!({
            "units":"mm","separation":1e-6,
            "profiles":[{"kind":"rectangle","width":4,"height":4},{"kind":"rectangle","width":2,"height":2},
                {"kind":"circle","radius":0.5},{"kind":"rectangle","width":1,"height":1}],
            "nodes":nodes,"roots":[{"name":"part","node":root}]
        })
    }

    /// What building a generated document gave, in its part's own
    /// coordinates: the whole boundary and its volume, bit for bit.
    fn outcome(
        value: serde_json::Value,
    ) -> Result<(exedra_analytic::body::Body<Vec<SegTag>>, Option<u64>), String> {
        let request: Request = serde_json::from_value(value).unwrap();
        match request.build() {
            Ok(built) => {
                let source = &built.parts[0].source;
                Ok((source.to_body(), source.volume().ok().map(f64::to_bits)))
            }
            Err(error) => Err(format!("{error:?}")),
        }
    }

    #[test]
    fn documents_build_alike_wherever_they_lie() {
        let far = 2.0_f64.powi(53);
        let near = 2.0_f64.powi(30);
        let offsets = [[near, -near, near], [far, -far, far], [-far, near, 0.0]];
        let cases = 150;
        let mut built = 0;
        for case in 0..cases {
            let origin = outcome(generated(case, [0.0; 3]));
            built += usize::from(origin.is_ok());
            for offset in offsets {
                assert_eq!(
                    outcome(generated(case, offset)),
                    origin,
                    "case {case} at {offset:?}: {}",
                    generated(case, [0.0; 3])
                );
            }
        }
        assert!(built * 4 >= 150, "{built} of {cases} built");
    }
    #[test]
    fn a_part_reports_only_the_operations_that_built_it() {
        // A boss on a plate bored through: the bore built the plate, which
        // is not the boss's.
        let request: Request = serde_json::from_value(serde_json::json!({
            "units":"mm","separation":1e-6,
            "profiles":[{"kind":"rectangle","width":100,"height":70},{"kind":"rectangle","width":10,"height":10}],
            "nodes":[
                {"kind":"extrude","profile":0,"height":20},
                {"kind":"subtractThroughCylinder","base":0,"point":[30,0,10],"direction":[0,0,1],"radius":5,"separation":1,"feature":"hole"},
                {"kind":"onFace","host":1,"face":{"kind":"cap","end":"end"},"profile":1,"height":5,"offset":0,"at":[0,0]}
            ],
            "roots":[{"name":"boss","node":2},{"name":"plate","node":1}]
        }))
        .unwrap();
        let mut session = crate::Session::new();
        let metadata: serde_json::Value =
            serde_json::from_str(&session.build(request).unwrap()).unwrap();
        let [boss, plate] = [0, 1].map(|part| &metadata["parts"][part]);
        assert!(boss.get("machining").is_none(), "{boss}");
        assert_eq!(boss["family"], "extrusion");
        assert!(boss["measurements"]["volume"].get("basis").is_none());
        assert_eq!(
            plate["machining"]["operations"].as_array().unwrap().len(),
            1
        );
        assert_eq!(
            plate["measurements"]["volume"]["basis"],
            "constructorAndAnalyticMachining"
        );
    }
    #[test]
    fn bored_parts_keep_their_caps() {
        let request: Request = serde_json::from_value(serde_json::json!({
            "units":"mm","separation":1e-6,
            "profiles":[{"kind":"rectangle","width":100,"height":70}],
            "nodes":[
                {"kind":"extrude","profile":0,"height":20},
                {"kind":"throughBore","base":0,"point":[0,0,10],"direction":[1,0,1],"radius":8,"separation":2,"feature":"bore"}
            ],
            "roots":[{"name":"plate","node":1}]
        }))
        .unwrap();
        let mut session = crate::Session::new();
        let metadata: serde_json::Value =
            serde_json::from_str(&session.build(request).unwrap()).unwrap();
        let faces = metadata["parts"][0]["faces"].as_array().unwrap();
        for end in ["start", "end"] {
            let caps: Vec<_> = faces.iter().filter(|face| face["end"] == end).collect();
            assert_eq!(caps.len(), 1, "{end}");
            assert_eq!(caps[0]["role"], "cap");
        }
        let bore: Vec<_> = faces
            .iter()
            .filter(|face| face["feature"] == "bore")
            .collect();
        assert_eq!(bore.len(), 1);
        assert_eq!(bore[0]["role"], "boundary");
        assert_eq!(bore[0]["surface"], "cylinder");
        // A union of two blocks has two end caps, so neither is the part's
        // end cap.
        let request: Request =
            serde_json::from_value(set_operation_request("union", [5., 0., 3.])).unwrap();
        let metadata: serde_json::Value =
            serde_json::from_str(&session.build(request).unwrap()).unwrap();
        let faces = metadata["parts"][0]["faces"].as_array().unwrap();
        assert!(faces.iter().all(|face| face.get("end").is_none()));
        assert_eq!(faces.iter().filter(|face| face["role"] == "cap").count(), 4);
    }
    #[test]
    fn pocket_and_floor_refusals_name_what_is_wrong() {
        let refusal = |profiles: serde_json::Value, nodes: serde_json::Value| {
            let request: Request = serde_json::from_value(serde_json::json!({
                "units":"mm","separation":1e-6,"profiles":profiles,"nodes":nodes,
                "roots":[{"name":"part","node":1}]
            }))
            .unwrap();
            let error = request.build().unwrap_err();
            (error.code, error.operation)
        };
        let plate = serde_json::json!({"kind":"rectangle","width":40,"height":30});
        // A pocket region with a hole is refused for its profile.
        let profiles = serde_json::json!([
            plate,
            {"kind":"rectangle","width":10,"height":10},
            {"kind":"circle","radius":2},
            {"kind":"cutouts","profile":1,"template":2,"positions":[[0,0]]}
        ]);
        let pocket = |profile: u32, depth: f64| {
            serde_json::json!([
                {"kind":"extrude","profile":0,"height":10},
                {"kind":"pocket","base":0,"profile":profile,"end":"end","depth":depth,"at":[0,0]}
            ])
        };
        assert_eq!(
            refusal(profiles.clone(), pocket(3, 2.0)),
            ("pocket.profile", "solid.pocket")
        );
        // Too deep, it is refused as the pocket.
        assert_eq!(
            refusal(profiles.clone(), pocket(1, 12.0)),
            ("pocket.invalid", "solid.pocket")
        );
        // A pocket only an extrusion takes.
        let turned = serde_json::json!([
            {"kind":"revolve","profile":1,"angle":3.0},
            {"kind":"pocket","base":0,"profile":1,"end":"end","depth":1,"at":[0,0]}
        ]);
        assert_eq!(
            refusal(profiles, turned),
            ("operation.unsupportedFamily", "solid.pocket")
        );
        // A floor of a feature never authored, and of one that is no floor.
        let floor = |feature: &str| {
            serde_json::json!([
                {"kind":"extrude","profile":0,"height":10},
                {"kind":"onFace","host":0,"face":{"kind":"floor","feature":feature},"profile":2,"height":1,"offset":0,"at":[0,0]}
            ])
        };
        let named = serde_json::json!([
            plate,
            {"kind":"tagged","profile":0,"name":"rim"},
            {"kind":"rectangle","width":2,"height":2}
        ]);
        assert_eq!(
            refusal(named.clone(), floor("recess")),
            ("selection.missing", "workplane.floor")
        );
        assert_eq!(
            refusal(named, floor("rim")),
            ("selection.floor", "workplane.floor")
        );
    }
    #[test]
    fn native_work_counts_every_build() {
        // A block of a 66-sided comb, and `bosses` of it on its end cap,
        // each a root, or the block alone.
        let request = |bosses: u32| -> Request {
            let mut points: Vec<_> = (0..64_u32)
                .map(|k| [f64::from(k), f64::from(1 + k % 2)])
                .collect();
            points.extend([[63.0, 0.0], [0.0, 0.0]]);
            let mut nodes =
                alloc::vec![serde_json::json!({"kind":"extrude","profile":0,"height":4})];
            let mut roots = alloc::vec![];
            for k in 1..=bosses {
                nodes.push(serde_json::json!({"kind":"onFace","host":0,"face":{"kind":"cap","end":"end"},"profile":0,"height":1,"offset":0,"at":[0,0]}));
                roots.push(serde_json::json!({"name":format!("boss {k}"),"node":k}));
            }
            if roots.is_empty() {
                roots.push(serde_json::json!({"name":"block","node":0}));
            }
            serde_json::from_value(serde_json::json!({
                "units":"mm","separation":1e-6,
                "profiles":[{"kind":"polygon","points":points}],
                "nodes":nodes,"roots":roots
            }))
            .unwrap()
        };
        assert!(request(0).validate().is_ok());
        // The same root twice is built once.
        let mut twice = request(0);
        twice.roots.push(Root {
            name: "again".into(),
            node: 0,
        });
        assert!(twice.validate().is_ok());
        // Each boss builds the block again as its support, and the block is
        // built once more to find its cap: 63 of them are past the budget,
        // though no one node is.
        // A union of a node with itself, again and again, builds its block
        // once, and each union once.
        let mut nodes = alloc::vec![serde_json::json!({"kind":"extrude","profile":0,"height":1})];
        for k in 0..12 {
            nodes.push(serde_json::json!({"kind":"union","base":k,"other":k}));
        }
        let shared: Request = serde_json::from_value(serde_json::json!({
            "units":"mm","separation":1e-6,
            "profiles":[{"kind":"rectangle","width":1,"height":1}],
            "nodes":nodes,"roots":[{"name":"shared","node":12}]
        }))
        .unwrap();
        let built = shared.build().unwrap();
        assert!((built.parts[0].source.volume().unwrap() - 1.0).abs() < 1e-12);
        // Each of `pockets` distinct pockets cut into one 128-sided block,
        // united in a balanced tree: lowering builds the block again for
        // each pocket, as part of building it.
        let fan = |pockets: usize| -> Request {
            let mut points: Vec<_> = (0..64).map(|k| [f64::from(2 * k - 63), -10.0]).collect();
            points.extend((0..64).map(|k| [f64::from(63 - 2 * k), 10.0]));
            let mut nodes =
                alloc::vec![serde_json::json!({"kind":"extrude","profile":0,"height":10})];
            let mut level: Vec<usize> = (0..pockets)
                .map(|_| {
                    nodes.push(serde_json::json!({"kind":"pocket","base":0,"profile":1,"end":"end","depth":1,"at":[0,0]}));
                    nodes.len() - 1
                })
                .collect();
            while level.len() > 1 {
                level = level
                    .chunks(2)
                    .map(|pair| match pair {
                        [base, other] => {
                            nodes.push(
                                serde_json::json!({"kind":"union","base":base,"other":other}),
                            );
                            nodes.len() - 1
                        }
                        [alone] => *alone,
                        _ => unreachable!(),
                    })
                    .collect();
            }
            serde_json::from_value(serde_json::json!({
                "units":"mm","separation":1e-6,
                "profiles":[{"kind":"polygon","points":points},{"kind":"rectangle","width":2,"height":2}],
                "nodes":nodes,"roots":[{"name":"fan","node":level[0]}]
            }))
            .unwrap()
        };
        assert!(fan(16).validate().is_ok());
        assert_eq!(
            fan(128).validate().unwrap_err().code,
            "budget.nativeSegments"
        );
        // A chain of `pockets` distinct pockets in that block: each rebuilds
        // the block's whole boundary, its pockets so far included.
        let chain = |pockets: u32| -> Request {
            let mut points: Vec<_> = (0..64).map(|k| [f64::from(2 * k - 63), -10.0]).collect();
            points.extend((0..64).map(|k| [f64::from(63 - 2 * k), 10.0]));
            let mut nodes =
                alloc::vec![serde_json::json!({"kind":"extrude","profile":0,"height":10})];
            for k in 0..pockets {
                nodes.push(
                    serde_json::json!({"kind":"pocket","base":k,"profile":1,"end":"end",
                    "depth":1,"at":[-62.0 + 2.0 * f64::from(k), 0]}),
                );
            }
            serde_json::from_value(serde_json::json!({
                "units":"mm","separation":1e-6,
                "profiles":[{"kind":"polygon","points":points},{"kind":"rectangle","width":1,"height":1}],
                "nodes":nodes,"roots":[{"name":"chain","node":pockets}]
            }))
            .unwrap()
        };
        // Two finishes of every corner of a 1500-gon, each a root: each
        // builds the 1500 sides, then rebuilds them with a side more at
        // each corner.
        let finished = |roots: usize| -> Request {
            let points: Vec<_> = (0..1500)
                .map(|k| {
                    let angle = core::f64::consts::TAU * f64::from(k) / 1500.0;
                    [1e4 * angle.cos(), 1e4 * angle.sin()]
                })
                .collect();
            let roots: Vec<_> = (0..roots)
                .map(|k| serde_json::json!({"name":format!("finish {k}"),"node":k + 1}))
                .collect();
            serde_json::from_value(serde_json::json!({
                "units":"mm","separation":1e-6,
                "profiles":[{"kind":"polygon","points":points},{"kind":"tagged","profile":0,"name":"rim"}],
                "nodes":[
                    {"kind":"extrude","profile":1,"height":1},
                    {"kind":"axialFinish","base":0,"feature":"rim","treatment":"chamfer","size":0.1,"transition":"first"},
                    {"kind":"axialFinish","base":0,"feature":"rim","treatment":"chamfer","size":0.2,"transition":"second"}
                ],
                "roots":roots
            }))
            .unwrap()
        };
        assert!(finished(1).validate().is_ok());
        assert_eq!(
            finished(2).validate().unwrap_err().code,
            "budget.nativeSegments"
        );
        assert!(chain(16).validate().is_ok());
        assert_eq!(
            chain(63).validate().unwrap_err().code,
            "budget.nativeSegments"
        );
        assert!(request(30).validate().is_ok());
        assert_eq!(
            request(63).validate().unwrap_err().code,
            "budget.nativeSegments"
        );
    }
}
