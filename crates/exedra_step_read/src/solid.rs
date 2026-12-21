// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Reconstruct one convex planar solid in the representation's local metres.

use crate::{DataError, DataProblem as Problem, Entity, Kind, data::Result};
use alloc::{collections::BTreeMap, vec, vec::Vec};
use exedra_analytic::{
    body::{
        Body, BodyError, BodyParts, BoundaryLoop, Coedge, Edge, EdgeId, Face, LoopId, LoopTrims,
        Sense, TrimCurve, ValidationPolicy, VertexId,
    },
    geometry::{Curve, ParameterDomain, ParameterRange, Surface},
    validation::{
        BoundaryValidationError, BoundaryValidationPolicy, ConvexSolidError, ConvexSolidReport,
    },
};
use exedra_math::{add, dot, normalize, scale, sub};

/// A checked local body and its STEP correspondence.
#[derive(Debug)]
pub struct ConvexSolid {
    /// Face and edge roles are the source `ADVANCED_FACE` and `EDGE_CURVE` numbers.
    pub body: Body<u64, u64>,
    /// `VERTEX_POINT` numbers in native vertex order.
    pub vertex_sources: Vec<u64>,
    /// Validation evidence in metres, including signed volume in cubic metres.
    pub report: ConvexSolidReport,
}

/// Why an item could not be reconstructed. The source document remains usable.
#[derive(Debug)]
pub enum SolidError {
    /// Missing or unsupported STEP data.
    Data(DataError),
    /// Local edge, loop or surface correspondence failed.
    Geometry {
        /// Offending source entity, or the solid for a whole-body failure.
        source: u64,
        /// Native validation failure.
        error: BodyError,
    },
    /// Closed topology or convex geometry could not be established.
    Validation {
        /// Offending source entity, or the solid for a whole-body failure.
        source: u64,
        /// Failed check or work limit.
        error: ConvexSolidError,
    },
}

impl core::fmt::Display for SolidError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::Data(err) => err.fmt(f),
            Self::Geometry { source, error } => write!(f, "STEP entity #{source}: {error}"),
            Self::Validation { source, error } => write!(f, "STEP entity #{source}: {error}"),
        }
    }
}
impl core::error::Error for SolidError {}
impl From<DataError> for SolidError {
    fn from(e: DataError) -> Self {
        Self::Data(e)
    }
}

impl Entity<'_> {
    /// Import a direct `MANIFOLD_SOLID_BREP` item of this advanced B-rep representation.
    ///
    /// Converts coordinates to metres once. Supply gap and chart tolerances in
    /// metres. Reuse the body across occurrences, applying each world matrix
    /// separately. Neither nearby vertices nor coincident edges are merged.
    ///
    /// # Errors
    /// Requires a single closed convex shell with one straight-edged boundary
    /// per planar face. Fails on unsupported geometry, inconsistent topology,
    /// a failed convex certificate or a validation work limit.
    pub fn convex_solid(
        self,
        solid: u64,
        policy: &BoundaryValidationPolicy,
    ) -> core::result::Result<ConvexSolid, SolidError> {
        let unit = self
            .follow("ADVANCED_BREP_SHAPE_REPRESENTATION", 2)?
            .metres_per_unit()?;
        let item = self.arg("ADVANCED_BREP_SHAPE_REPRESENTATION", 1)?;
        if item.kind() != Kind::List {
            return Err(self.problem(Problem::Expected("shape items")).into());
        }
        let reference = item
            .children()
            .find(|v| v.reference() == Some(solid))
            .ok_or_else(|| self.problem(Problem::Expected("direct solid item")))?;
        let shell = self.resolve(reference)?.follow("MANIFOLD_SOLID_BREP", 1)?;
        let faces = shell.arg("CLOSED_SHELL", 1)?;
        if faces.kind() != Kind::List || faces.children().len() == 0 {
            return Err(shell
                .problem(Problem::Expected("closed shell faces"))
                .into());
        }
        let mut reader = Reader {
            unit,
            remaining: policy.max_coedges,
            ..Reader::default()
        };
        for v in faces.children() {
            reader.face(shell.resolve(v)?)?;
        }
        // One boundary per face, in shell order. Recover file IDs on
        // failure without keeping a second copy of all the edge roles.
        let face_source = |index| {
            faces
                .children()
                .nth(index)
                .and_then(|v| v.reference())
                .unwrap_or(solid)
        };
        let edge_source = |id| {
            reader
                .edges
                .iter()
                .find_map(|(&number, &edge)| (id == edge).then_some(number))
                .unwrap_or(solid)
        };
        let body = Body::try_from_parts(
            reader.parts,
            &ValidationPolicy {
                max_gap: policy.max_gap,
            },
        )
        .map_err(|error| {
            let source = match error {
                BodyError::DisconnectedLoop { loop_id, .. } => face_source(loop_id.index()),
                BodyError::EndpointGap { edge, .. } | BodyError::NonFiniteCurve { edge } => {
                    edge_source(edge)
                }
                BodyError::SurfaceGap { face, .. }
                | BodyError::TrimCorrespondence { face, .. }
                | BodyError::TrimDomain { face, .. }
                | BodyError::TrimClosure { face, .. }
                | BodyError::NonRegularSurface { face } => face_source(face.index()),
                _ => solid,
            };
            SolidError::Geometry { source, error }
        })?;
        let report = body.validate_convex_solid(policy).map_err(|error| {
            let source = match &error {
                ConvexSolidError::Boundary(BoundaryValidationError::EdgeIncidence {
                    edge, ..
                }) => edge_source(*edge),
                ConvexSolidError::Boundary(
                    BoundaryValidationError::Winding { face, .. }
                    | BoundaryValidationError::PolygonArrangement { face, .. },
                )
                | ConvexSolidError::Halfspace { face, .. }
                | ConvexSolidError::NonconvexFace { face } => face_source(face.index()),
                _ => solid,
            };
            SolidError::Validation { source, error }
        })?;
        Ok(ConvexSolid {
            body,
            vertex_sources: reader.vertex_sources,
            report,
        })
    }

    fn flag(self, kind: &'static str, index: usize) -> Result<bool> {
        match self.arg(kind, index)?.text() {
            ".T." => Ok(true),
            ".F." => Ok(false),
            _ => Err(self.problem(Problem::Expected("boolean"))),
        }
    }

    // A bounded portion of a STEP line is determined by the authoritative
    // endpoint vertices. Normalize its parameter to length along the edge.
    fn line<const N: usize>(self, unit: f64, same: bool) -> Result<([f64; 3], [f64; 3])> {
        let point = self
            .follow("LINE", 1)?
            .coordinates::<N>("CARTESIAN_POINT")?;
        let vector = self.follow("LINE", 2)?;
        let ratios = vector.follow("VECTOR", 1)?.coordinates::<N>("DIRECTION")?;
        let magnitude = vector.arg("VECTOR", 2)?.text().parse::<f64>().unwrap_or(0.);
        if !magnitude.is_finite() || magnitude <= 0. {
            return Err(vector.problem(Problem::Expected("positive vector magnitude")));
        }
        let extend = |v: [f64; N]| [v[0], v[1], v.get(2).copied().unwrap_or(0.)];
        let dir = normalize(extend(ratios)).ok_or_else(|| vector.problem(Problem::Axes))?;
        Ok((
            scale(extend(point), unit),
            if same { dir } else { scale(dir, -1.) },
        ))
    }
}

#[derive(Default)]
struct Reader {
    unit: f64,
    remaining: usize,
    vertices: BTreeMap<u64, VertexId>,
    vertex_sources: Vec<u64>,
    edges: BTreeMap<u64, EdgeId>,
    parts: BodyParts<u64, u64>,
}

impl Reader {
    fn vertex(&mut self, source: Entity<'_>) -> Result<VertexId> {
        if let Some(&id) = self.vertices.get(&source.number()) {
            return Ok(id);
        }
        let point = source
            .follow("VERTEX_POINT", 1)?
            .coordinates("CARTESIAN_POINT")?;
        let id = VertexId(index(source, self.parts.vertices.len())?);
        self.parts.vertices.push(scale(point, self.unit));
        self.vertices.insert(source.number(), id);
        self.vertex_sources.push(source.number());
        Ok(id)
    }

    fn edge(&mut self, source: Entity<'_>, line: Entity<'_>, same: bool) -> Result<EdgeId> {
        if let Some(&id) = self.edges.get(&source.number()) {
            return Ok(id);
        }
        let start = self.vertex(source.follow("EDGE_CURVE", 1)?)?;
        let end = self.vertex(source.follow("EDGE_CURVE", 2)?)?;
        let (origin, direction) = line.line::<3>(self.unit, same)?;
        let t = |id: VertexId| dot(sub(self.parts.vertices[id.index()], origin), direction);
        let range = ParameterRange::new(t(start), t(end))
            .map_err(|_| source.problem(Problem::Expected("increasing edge interval")))?;
        let curve =
            Curve::line(origin, direction).map_err(|_| line.problem(Problem::Expected("line")))?;
        let id = EdgeId(index(source, self.parts.edges.len())?);
        self.parts
            .edges
            .push(Edge::new(curve, range, start, end, source.number()));
        self.edges.insert(source.number(), id);
        Ok(id)
    }

    fn face(&mut self, source: Entity<'_>) -> Result<()> {
        let plane = source.follow("ADVANCED_FACE", 2)?;
        let surface = Surface::plane(plane.follow("PLANE", 1)?.frame(self.unit)?)
            .map_err(|_| plane.problem(Problem::Axes))?;
        let sense = if source.flag("ADVANCED_FACE", 3)? {
            Sense::Forward
        } else {
            Sense::Reverse
        };
        let bound = source.single("ADVANCED_FACE", 1)?;
        let kind = if bound.find("FACE_OUTER_BOUND")?.is_some() {
            "FACE_OUTER_BOUND"
        } else {
            "FACE_BOUND"
        };
        let forward = bound.flag(kind, 2)?;
        let boundary = bound.follow(kind, 1)?;
        let list = boundary.arg("EDGE_LOOP", 1)?;
        let count = list.children().len();
        if list.kind() != Kind::List || count < 3 {
            return Err(boundary.problem(Problem::Expected("polygon loop")));
        }
        self.remaining = self
            .remaining
            .checked_sub(count)
            .ok_or_else(|| boundary.problem(Problem::Expected("coedge budget")))?;
        let mut coedges = Vec::with_capacity(count);
        let mut curves = Vec::with_capacity(count);
        let mut min = [f64::INFINITY; 2];
        let mut max = [f64::NEG_INFINITY; 2];
        for item in list.children() {
            let oriented = boundary.resolve(item)?;
            if oriented.arg("ORIENTED_EDGE", 1)?.kind() != Kind::Derived
                || oriented.arg("ORIENTED_EDGE", 2)?.kind() != Kind::Derived
            {
                return Err(oriented.problem(Problem::Expected("derived edge endpoints")));
            }
            let source_edge = oriented.follow("ORIENTED_EDGE", 3)?;
            let same = source_edge.flag("EDGE_CURVE", 4)?;
            let geometry = source_edge.follow("EDGE_CURVE", 3)?;
            let (line, chart) = geometry.lines(plane)?;
            let edge = self.edge(source_edge, line, same)?;
            let reversed = oriented.flag("ORIENTED_EDGE", 4)? != forward;
            coedges.push(Coedge { edge, reversed });
            let e = &self.parts.edges[edge.index()];
            let project = |v: VertexId| {
                surface
                    .parameters(self.parts.vertices[v.index()])
                    .ok_or_else(|| plane.problem(Problem::NonFinite))
            };
            let mut start = project(e.start)?;
            let mut end = project(e.end)?;
            if let Some(chart) = chart {
                // Preserve the authored chart line, including its offset.
                // Body validation checks the full correspondence with the 3D line.
                let (origin, dir) = chart.line::<2>(self.unit, same)?;
                let t = |[u, v]: [f64; 2]| dot(sub([u, v, 0.], origin), dir);
                let at = |s| {
                    let [u, v, _] = add(origin, scale(dir, s));
                    [u, v]
                };
                if t(start) >= t(end) {
                    return Err(chart.problem(Problem::Expected("forward chart line")));
                }
                (start, end) = (at(t(start)), at(t(end)));
            }
            for uv in [start, end] {
                for i in 0..2 {
                    min[i] = min[i].min(uv[i]);
                    max[i] = max[i].max(uv[i]);
                }
            }
            curves.push(TrimCurve::Line { start, end });
        }
        if !forward {
            coedges.reverse();
            curves.reverse();
        }
        let loop_id = LoopId(index(boundary, self.parts.loops.len())?);
        let interval = |i: usize| {
            ParameterRange::new(min[i], max[i])
                .map_err(|_| source.problem(Problem::Expected("finite face extent")))
        };
        let domain = ParameterDomain {
            u: interval(0)?,
            v: interval(1)?,
        };
        self.parts.loops.push(BoundaryLoop { coedges });
        self.parts.trims.push(LoopTrims { loop_id, curves });
        self.parts.faces.push(Face {
            surface,
            domain,
            sense,
            loops: vec![loop_id],
            role: source.number(),
        });
        Ok(())
    }
}

fn index(entity: Entity<'_>, n: usize) -> Result<u32> {
    u32::try_from(n).map_err(|_| entity.problem(Problem::Expected("32-bit table index")))
}

impl<'a> Entity<'a> {
    fn lines(self, plane: Self) -> Result<(Self, Option<Self>)> {
        if self.find("SURFACE_CURVE")?.is_none() {
            return Ok((self, None));
        }
        let line = self.follow("SURFACE_CURVE", 1)?;
        let associated = self.arg("SURFACE_CURVE", 2)?;
        if associated.kind() != Kind::List
            || associated.children().len() != 2
            || !matches!(
                self.arg("SURFACE_CURVE", 3)?.text(),
                ".CURVE_3D." | ".PCURVE_S1." | ".PCURVE_S2."
            )
        {
            return Err(self.problem(Problem::Expected("two planar pcurves")));
        }
        let mut chart = None;
        for item in associated.children() {
            let p = self.resolve(item)?;
            if p.follow("PCURVE", 1)?.number() == plane.number() {
                let geometry = p
                    .follow("PCURVE", 2)?
                    .single("DEFINITIONAL_REPRESENTATION", 1)?;
                if chart.replace(geometry).is_some() {
                    return Err(self.problem(Problem::Ambiguous("pcurve")));
                }
            }
        }
        Ok((
            line,
            Some(chart.ok_or_else(|| self.problem(Problem::Expected("pcurve on face")))?),
        ))
    }
}
