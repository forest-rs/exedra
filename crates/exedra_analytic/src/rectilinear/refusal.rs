// Copyright 2027 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::{EdgeId, LoopId, VertexId};
use core::fmt;

/// First local condition preventing a face from entering the exact plane arrangement.
///
/// IDs refer to the offending operand. Axes 0, 1 and 2 mean X, Y and Z in
/// the operation frame. Coordinates use the body's length unit. Compare the
/// reported values directly: a support gap accepted during body validation
/// need not satisfy the exact coordinate agreement required here.
#[derive(Clone, Copy, Debug, PartialEq)]
#[non_exhaustive]
pub enum FaceRefusal {
    /// The support is not a plane.
    NonPlanar,
    /// The oriented normal is not a signed coordinate unit vector.
    ObliquePlane {
        /// Oriented plane normal.
        normal: [f64; 3],
    },
    /// A parameter direction varies along the normal axis.
    PlaneBasis {
        /// Expected constant axis.
        axis: usize,
    },
    /// An orthogonal loop needs at least four directed edges.
    ShortLoop {
        /// Source loop.
        loop_id: LoopId,
        /// Actual number of directed edges.
        count: usize,
    },
    /// The edge has no straight line support.
    NonLinearEdge {
        /// Source edge.
        edge: EdgeId,
    },
    /// A vertex differs from the exact coordinate of its supporting plane.
    VertexOffPlane {
        /// First mismatched endpoint in traversal order.
        vertex: VertexId,
        /// Constant axis.
        axis: usize,
        /// Plane coordinate.
        expected: f64,
        /// Vertex coordinate.
        actual: f64,
    },
    /// The vertex cannot be projected into the plane chart.
    Projection {
        /// Source vertex.
        vertex: VertexId,
    },
    /// A projected coordinate lies outside the declared parameter interval.
    OutsideDomain {
        /// Source vertex.
        vertex: VertexId,
        /// Zero for U, one for V.
        parameter: usize,
        /// Projected parameter value.
        value: f64,
        /// Declared interval, before arithmetic padding.
        bounds: [f64; 2],
    },
    /// Projected endpoints must differ in exactly one coordinate.
    NonAxialEdge {
        /// Source edge.
        edge: EdgeId,
    },
    /// The line varies along a coordinate fixed by its endpoints.
    LineDirection {
        /// Source edge.
        edge: EdgeId,
        /// Expected constant axis.
        axis: usize,
        /// Nonzero component of the line direction.
        component: f64,
    },
    /// A fixed line coordinate differs from its endpoint coordinate.
    VertexOffLine {
        /// Source edge.
        edge: EdgeId,
        /// Directed start vertex.
        vertex: VertexId,
        /// Constant axis.
        axis: usize,
        /// Line coordinate.
        expected: f64,
        /// Vertex coordinate.
        actual: f64,
    },
    /// The signed area is zero or nonfinite.
    IndeterminateArea {
        /// Source loop.
        loop_id: LoopId,
    },
    /// Loop winding disagrees with the face sense or hole role.
    WrongWinding {
        /// Source loop.
        loop_id: LoopId,
    },
    /// A loop crosses, touches or overlaps itself.
    NonSimpleLoop {
        /// Source loop.
        loop_id: LoopId,
    },
    /// Two loops intersect or touch.
    LoopContact {
        /// Source loops in face order.
        loops: [LoopId; 2],
    },
    /// A hole lies outside the outer loop.
    HoleOutside {
        /// Source hole.
        loop_id: LoopId,
    },
    /// One hole encloses another.
    NestedHoles {
        /// Source loops in face order.
        loops: [LoopId; 2],
    },
}

impl fmt::Display for FaceRefusal {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NonPlanar => f.write_str("expected a planar support"),
            Self::ObliquePlane { normal } => {
                write!(f, "expected an axis-aligned plane normal, got {normal:?}")
            }
            Self::PlaneBasis { axis } => write!(f, "plane basis varies along normal axis {axis}"),
            Self::ShortLoop { loop_id, count } => write!(
                f,
                "loop {} has {count} edges, expected at least four",
                loop_id.0
            ),
            Self::NonLinearEdge { edge } => {
                write!(f, "edge {} requires a straight line support", edge.0)
            }
            Self::VertexOffPlane {
                vertex,
                axis,
                expected,
                actual,
            } => write!(
                f,
                "vertex {} has coordinate {actual:?} on axis {axis}, expected plane coordinate {expected:?}",
                vertex.0
            ),
            Self::Projection { vertex } => {
                write!(f, "cannot project vertex {} onto the plane", vertex.0)
            }
            Self::OutsideDomain {
                vertex,
                parameter,
                value,
                bounds,
            } => write!(
                f,
                "vertex {} projects to parameter {parameter} value {value:?} outside {bounds:?}",
                vertex.0
            ),
            Self::NonAxialEdge { edge } => {
                write!(f, "edge {} must vary along exactly one axis", edge.0)
            }
            Self::LineDirection {
                edge,
                axis,
                component,
            } => write!(
                f,
                "edge {} has direction {component:?} on fixed axis {axis}",
                edge.0
            ),
            Self::VertexOffLine {
                edge,
                vertex,
                axis,
                expected,
                actual,
            } => write!(
                f,
                "vertex {} has coordinate {actual:?} on axis {axis}, expected line coordinate {expected:?} on edge {}",
                vertex.0, edge.0
            ),
            Self::IndeterminateArea { loop_id } => {
                write!(f, "loop {} has zero or nonfinite area", loop_id.0)
            }
            Self::WrongWinding { loop_id } => {
                write!(f, "loop {} has the wrong winding for this face", loop_id.0)
            }
            Self::NonSimpleLoop { loop_id } => write!(f, "loop {} intersects itself", loop_id.0),
            Self::LoopContact { loops: [a, b] } => {
                write!(f, "loops {} and {} touch or intersect", a.0, b.0)
            }
            Self::HoleOutside { loop_id } => {
                write!(f, "hole {} lies outside the outer loop", loop_id.0)
            }
            Self::NestedHoles { loops: [a, b] } => {
                write!(f, "holes {} and {} are nested", a.0, b.0)
            }
        }
    }
}
