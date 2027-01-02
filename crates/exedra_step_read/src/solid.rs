// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Reconstruct a shared analytic boundary in the representation's local metres.

use crate::{DataError, DataProblem as Problem, Entity, Kind, data::Result};
use alloc::{collections::BTreeMap, vec::Vec};
use exedra_analytic::{
    body::{
        Body, BodyError, BodyParts, BoundaryLoop, Coedge, Edge, EdgeId, Face, LoopId, LoopTrims,
        Sense, TrimCurve, ValidationPolicy, VertexId,
    },
    geometry::{Curve, ParameterDomain, ParameterRange, Surface},
    validation::{
        BoundaryInspection, BoundaryStatus, BoundaryValidationError, BoundaryValidationPolicy,
        BoundaryValidationReport, ConvexSolidError, ConvexSolidReport, SplineBoundaryError,
    },
};
use exedra_math::{add, dot, normalize, scale, sub};

mod patch;
mod pcurve;
mod poles;
mod rims;
mod round;
mod spline;
pub use patch::{SplineFace, SplineFaceError};
use pcurve::Chart;

/// A closed boundary with local validation evidence. Check the report's
/// face trim statuses before relying on arrangement checks. Closed incidence
/// alone does not establish outward orientation or absence of intersections.
#[derive(Debug)]
pub struct Boundary {
    /// A face or explicit edge carries its own STEP number. Both arcs
    /// of a split rim retain its edge number. An inferred seam or
    /// collapsed pole carries the number of its face.
    /// See [`Self::inferred_seams`].
    pub body: Body<u64, u64>,
    /// Source vertex numbers in native order. An implicit pole carries
    /// its face number. A new seam endpoint carries the split edge number.
    pub vertex_sources: Vec<u64>,
    /// Topology, curve agreement and individual face arrangement results.
    pub report: BoundaryValidationReport,
}

impl Boundary {
    /// Generated seam IDs and the source `ADVANCED_FACE` that required each.
    /// Each is reported once, in face order. An explicit seam retains its
    /// own `EDGE_CURVE` role and does not appear here.
    pub fn inferred_seams(&self) -> impl Iterator<Item = (EdgeId, u64)> + '_ {
        self.body.faces().iter().flat_map(|face| {
            face.loops
                .iter()
                .flat_map(|id| &self.body.loops()[id.index()].coedges)
                .filter_map(|co| {
                    let edge = &self.body.edges()[co.edge.index()];
                    (!co.reversed && !edge.is_collapsed() && edge.role == face.role)
                        .then_some((co.edge, face.role))
                })
        })
    }
}

/// Diagnostic reconstruction of one STEP solid, including failed checks.
///
/// Unlike [`Boundary`], the body may be open or disconnected. Check
/// [`Self::status`] before relying on local boundary evidence.
#[derive(Debug)]
pub struct InspectedBoundary {
    /// Source `MANIFOLD_SOLID_BREP` number.
    pub solid: u64,
    /// Locally admitted geometry. Face and edge roles follow [`Boundary::body`].
    pub body: Body<u64, u64>,
    /// Vertex provenance as in [`Boundary::vertex_sources`].
    pub vertex_sources: Vec<u64>,
    /// Native results. A native boundary may have multiple shells.
    pub report: BoundaryInspection,
}

impl InspectedBoundary {
    /// Apply the STEP single-shell requirement in addition to native checks.
    /// Global intersections and material orientation remain outside this scope.
    #[must_use]
    pub fn status(&self) -> BoundaryStatus {
        if self.report.shells.len() != 1 {
            BoundaryStatus::Invalid
        } else {
            self.report.status()
        }
    }

    /// Pair each native violation with its STEP entity number, falling back
    /// to the solid for a whole-body issue. Check [`Self::status`] separately
    /// for unsupported trims and the single-shell requirement.
    pub fn violations(&self) -> impl Iterator<Item = (u64, &BoundaryValidationError)> {
        self.report.violations.iter().map(|error| {
            let source = boundary_source(&self.body, &self.vertex_sources, self.solid, error);
            (source, error)
        })
    }
}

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
    /// Oriented incidence or a face arrangement failed.
    Boundary {
        /// File-local entity associated with the failed check.
        source: u64,
        /// Failed native boundary check.
        error: BoundaryValidationError,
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
            Self::Boundary { source, error } => write!(f, "STEP entity #{source}: {error}"),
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

fn boundary_source(
    body: &Body<u64, u64>,
    vertices: &[u64],
    solid: u64,
    error: &BoundaryValidationError,
) -> u64 {
    use BoundaryValidationError as E;
    match error {
        E::EdgeIncidence { edge, .. } => body.edges().get(edge.index()).map_or(solid, |e| e.role),
        E::DisconnectedVertexLink { vertex } => {
            vertices.get(vertex.index()).copied().unwrap_or(solid)
        }
        E::CollapsedLoop { face, .. }
        | E::Winding { face, .. }
        | E::PolygonArrangement { face, .. }
        | E::ChartLoop { face, .. }
        | E::ChartDomain { face, .. }
        | E::HoleContainment { face, .. }
        | E::CylinderWidth { face, .. } => body.faces().get(face.index()).map_or(solid, |f| f.role),
        _ => solid,
    }
}

/// One open parameter-space join on a reconstructed face, before body admission.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TrimGap {
    /// Source face number.
    pub face: u64,
    /// Zero-based loop index on the reconstructed face.
    pub loop_index: usize,
    /// Incoming coedge index in the reconstructed loop, starting at zero.
    pub coedge: usize,
    /// Incoming and outgoing edge roles as in [`Boundary::body`].
    pub edges: [u64; 2],
    /// Parameters in the face chart, with no angular wrapping.
    pub join: exedra_analytic::body::TrimJoin,
    /// Measured endpoint separation after lifting to 3D, when evaluable.
    pub distance_m: Option<f64>,
}

impl<'a> Entity<'a> {
    /// Inspect a direct solid with the same reader and limits as [`Self::boundary`].
    ///
    /// An open boundary can still have useful face diagnostics. Successful
    /// reconstruction retains the original source identities and all independent
    /// findings. It makes no repairs. Use [`InspectedBoundary::status`] to
    /// distinguish failed checks, incomplete evidence and a verified boundary.
    ///
    /// # Errors
    /// Refuses unreadable or unsupported input, failed local geometry admission,
    /// invalid policy and exhausted work budgets.
    pub fn inspect_boundary(
        self,
        solid: u64,
        policy: &BoundaryValidationPolicy,
    ) -> core::result::Result<InspectedBoundary, SolidError> {
        let (body, vertex_sources) = self.read_body(solid, policy)?;
        let report = body
            .inspect_boundary(policy)
            .map_err(|error| SolidError::Boundary {
                source: boundary_source(&body, &vertex_sources, solid, &error),
                error,
            })?;
        Ok(InspectedBoundary {
            solid,
            body,
            vertex_sources,
            report,
        })
    }

    /// Read a direct solid item of a simple shape or advanced B-rep representation.
    /// Reconstruct one closed shell of planes, cylinders, cones, spheres,
    /// ring tori and spline patches bounded by lines, conics or supported
    /// B-splines. Spline patches support the layouts of [`Self::spline_face`]
    /// and projected interior loops on regular patches. For holes supply an
    /// explicit exterior of at least three edges. Coordinates
    /// are local metres. Cone semi-angles require a radian context.
    ///
    /// A cylindrical face can have holes when a multi-edge
    /// `FACE_OUTER_BOUND` supplies the chart and each inner loop fits
    /// on one unique angular copy. Arrangement checks remain independent.
    ///
    /// Two full circular rims can bound a cylinder, cone or sphere. When
    /// both charts are inferred and their starts need distinct meridians,
    /// split the upper rim at the lower meridian on both incident faces.
    /// Each affected loop costs one additional coedge. A single circular rim can
    /// close at a cone apex or a spherical pole, optionally identified by
    /// a vertex loop. On a sphere the oriented rim and face sense determine
    /// which cap to keep. With no authored pcurves, the first circular rim
    /// sets the polar axis of the sphere chart. On an inferred loop of
    /// circular arcs a polar corner can instead require a rotated chart.
    /// This keeps the original center, radius and spatial edges.
    /// A lone vertex loop on a sphere fixes one pole of a complete
    /// sphere. Its antipode and the seam are generated on that face.
    /// On a full ring torus a single vertex loop anchors both a parallel
    /// and a meridian. Each is shared by opposite sides of one chart.
    /// A generated seam consumes two coedges and a pole
    /// consumes one. Generated seams and poles carry the face number.
    ///
    /// For oblique circular cuts on spheres, elliptical cuts on cones
    /// and bounded circular or elliptical cuts on cylinders,
    /// a projected degree-one parameter spline can retain the original 3D
    /// conic. Each inferred spline uses at most 4096 segments, charges the
    /// spline budget below, and must pass whole-interval correspondence.
    ///
    /// Explicit cylindrical spline pcurves use radians and local lengths.
    /// Their bases must match the 3D spline. A two-control segment can
    /// also trim a straight generator or circular rim.
    /// Direct splines can follow a generator, an ordered cylinder or cone
    /// rim, or a continuous local projection on a cylinder, cone or ring
    /// torus. Both torus angles can reverse along a single spline.
    /// Toroidal faces also accept circles of constant U or V. Explicit parameter
    /// lines on either periodic axis require a radian context.
    ///
    /// A B-spline edge traverses the full curve. A direct closed edge can
    /// move its seam to its declared vertex. This charges up to 64 search
    /// splits plus the control count, times the squared order. Each 3D spline
    /// and each of its parameter curves charges control count times order
    /// squared against a separate phase of `policy.max_pair_tests`. A surface
    /// charges its control count times the sum of its two squared orders.
    /// An inferred rectangle additionally charges up to 48 corner evaluations
    /// and one restriction at the same cost as decoding the surface.
    ///
    /// Inspect `report.face_trims` for unsupported arrangements. For the
    /// stronger planar convex certificate use [`Self::convex_solid`].
    ///
    /// # Errors
    /// Refuses unsupported geometry, disconnected or open shells, failed
    /// correspondence checks and exhausted validation budgets.
    pub fn boundary(
        self,
        solid: u64,
        policy: &BoundaryValidationPolicy,
    ) -> core::result::Result<Boundary, SolidError> {
        let (body, vertex_sources) = self.read_body(solid, policy)?;
        let report = body
            .validate_boundary(policy)
            .map_err(|error| SolidError::Boundary {
                source: boundary_source(&body, &vertex_sources, solid, &error),
                error,
            })?;
        if report.shells.len() != 1 {
            return Err(self
                .doc
                .entity(solid)
                .expect("resolved solid")
                .problem(Problem::Expected("one connected shell"))
                .into());
        }
        Ok(Boundary {
            body,
            vertex_sources,
            report,
        })
    }

    /// Import a direct `MANIFOLD_SOLID_BREP` item of this shape representation.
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
        let (body, vertex_sources) = self.read_body(solid, policy)?;
        let report = body.validate_convex_solid(policy).map_err(|error| {
            let source = match &error {
                ConvexSolidError::Boundary(e) => boundary_source(&body, &vertex_sources, solid, e),
                ConvexSolidError::Halfspace { face, .. }
                | ConvexSolidError::NonconvexFace { face }
                | ConvexSolidError::UnsupportedFace { face } => body.faces()[face.index()].role,
                _ => solid,
            };
            SolidError::Validation { source, error }
        })?;
        Ok(ConvexSolid {
            body,
            vertex_sources,
            report,
        })
    }

    /// Visit every open join on reconstructed explicit chart loops, including
    /// when the first such join prevents [`Self::inspect_boundary`] from
    /// admitting a body. The callback receives source face and edge numbers
    /// in face, loop and coedge order. No endpoints are moved.
    ///
    /// These findings describe the chosen parameter ranges. An overlong
    /// range can produce a large apparent gap on otherwise sound input.
    /// A small lifted gap alone does not authorize chart repair.
    ///
    /// # Errors
    /// Returns a reconstruction or endpoint evaluation error. Discard any
    /// partial findings if traversal fails.
    pub fn visit_trim_gaps(
        self,
        solid: u64,
        policy: &BoundaryValidationPolicy,
        mut visit: impl FnMut(TrimGap),
    ) -> core::result::Result<(), SolidError> {
        let (reader, _) = self.read_parts(solid, policy)?;
        let parts = &reader.parts;
        let mut charts = alloc::vec![None;parts.loops.len()];
        for chart in &parts.trims {
            charts[chart.loop_id.index()] = Some(chart);
        }
        for face in &parts.faces {
            for (loop_index, id) in face.loops.iter().enumerate() {
                let Some(chart) = charts[id.index()] else {
                    continue;
                };
                let ring = &parts.loops[id.index()];
                for i in 0..ring.coedges.len() {
                    let join = chart.join(ring, i).ok_or_else(|| {
                        self.problem(Problem::Expected("evaluable trim endpoints"))
                    })?;
                    if !join.is_closed() {
                        let edges = [i, (i + 1) % ring.coedges.len()]
                            .map(|k| parts.edges[ring.coedges[k].edge.index()].role);
                        visit(TrimGap {
                            face: face.role,
                            loop_index,
                            coedge: i,
                            edges,
                            join,
                            distance_m: join.distance(&face.surface),
                        });
                    }
                }
            }
        }
        Ok(())
    }

    fn read_parts(
        self,
        solid: u64,
        policy: &BoundaryValidationPolicy,
    ) -> core::result::Result<(Reader, crate::Value<'a>), SolidError> {
        let kind = self.shape_kind()?;
        let context = self.follow(kind, 2)?;
        let unit = context.metres_per_unit()?;
        let item = self.arg(kind, 1)?;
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
            max_gap: policy.max_gap,
            remaining: policy.max_coedges,
            spline_work: policy.max_pair_tests,
            ..Reader::default()
        };
        for v in faces.children() {
            reader.face(shell.resolve(v)?)?;
        }
        reader.finish_rims()?;
        if reader.angular_chart {
            context.require_radians()?;
        }
        Ok((reader, faces))
    }

    fn read_body(
        self,
        solid: u64,
        policy: &BoundaryValidationPolicy,
    ) -> core::result::Result<(Body<u64, u64>, Vec<u64>), SolidError> {
        let (reader, faces) = self.read_parts(solid, policy)?;
        // Faces follow shell order. Recover file IDs on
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
                .or_else(|| {
                    reader
                        .splits
                        .iter()
                        .find_map(|(&number, split)| (id == split.tail).then_some(number))
                })
                .unwrap_or(solid)
        };
        let body = Body::try_from_parts_with_source_work(
            reader.parts,
            &ValidationPolicy {
                max_gap: policy.max_gap,
            },
            policy.max_source_work,
        )
        .map_err(|error| {
            let source = match error {
                BodyError::DisconnectedLoop { loop_id, .. } => reader.loop_sources[loop_id.index()],
                BodyError::EndpointGap { edge, .. } | BodyError::NonFiniteCurve { edge } => {
                    edge_source(edge)
                }
                BodyError::SplineBoundary {
                    error:
                        SplineBoundaryError::Edge(id)
                        | SplineBoundaryError::Corners(id)
                        | SplineBoundaryError::Correspondence(id),
                    ..
                } => edge_source(id),
                BodyError::SplineBoundary { face, .. }
                | BodyError::SourceBudget { face, .. }
                | BodyError::SurfaceGap { face, .. }
                | BodyError::TrimCorrespondence { face, .. }
                | BodyError::TrimDomain { face, .. }
                | BodyError::TrimClosure { face, .. }
                | BodyError::NonRegularSurface { face } => face_source(face.index()),
                _ => solid,
            };
            SolidError::Geometry { source, error }
        })?;
        Ok((body, reader.vertex_sources))
    }

    fn bound_loop(self) -> Result<(bool, Self)> {
        let kind = if self.find("FACE_OUTER_BOUND")?.is_some() {
            "FACE_OUTER_BOUND"
        } else {
            "FACE_BOUND"
        };
        Ok((self.flag(kind, 2)?, self.follow(kind, 1)?))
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
    max_gap: f64,
    angular_chart: bool,
    remaining: usize,
    spline_work: usize,
    loop_sources: Vec<u64>,
    vertices: BTreeMap<u64, VertexId>,
    vertex_sources: Vec<u64>,
    edges: BTreeMap<u64, EdgeId>,
    splits: BTreeMap<u64, rims::Split>,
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

    fn edge(
        &mut self,
        source: Entity<'_>,
        geometry: Entity<'_>,
        same: bool,
        direct: bool,
    ) -> Result<EdgeId> {
        if let Some(&id) = self.edges.get(&source.number()) {
            return Ok(id);
        }
        let start = self.vertex(source.follow("EDGE_CURVE", 1)?)?;
        let end = self.vertex(source.follow("EDGE_CURVE", 2)?)?;
        let a = self.parts.vertices[start.index()];
        let b = self.parts.vertices[end.index()];
        let (curve, range) = if geometry.find("CIRCLE")?.is_some()
            || geometry.find("ELLIPSE")?.is_some()
        {
            geometry.conic(self.unit, same, a, b, start == end)?
        } else if geometry.find(spline::KNOTS)?.is_some() {
            let c = geometry.read_spline([self.unit; 3], same, Some(&mut self.spline_work))?;
            // A parameter curve has its own authored traversal. Never move
            // just the 3D seam of such a pair.
            let c = if direct && start == end {
                spline::align_seam(geometry, c, a, self.max_gap, &mut self.spline_work)?
            } else {
                c
            };
            let [lo, hi] = c.domain();
            let invalid =
                || geometry.problem(Problem::Expected("continuous spline over the edge domain"));
            let range = ParameterRange::new(lo, hi).map_err(|_| invalid())?;
            let curve = Curve::nurbs(c).map_err(|_| invalid())?;
            (curve, range)
        } else {
            let (origin, direction) = geometry.line::<3>(self.unit, same)?;
            let t = |p| dot(sub(p, origin), direction);
            let range = ParameterRange::new(t(a), t(b))
                .map_err(|_| source.problem(Problem::Expected("increasing edge interval")))?;
            let curve = Curve::line(origin, direction)
                .map_err(|_| geometry.problem(Problem::Expected("line")))?;
            (curve, range)
        };
        let id = EdgeId(index(source, self.parts.edges.len())?);
        self.parts
            .edges
            .push(Edge::new(curve, range, start, end, source.number()));
        self.edges.insert(source.number(), id);
        Ok(id)
    }

    fn face(&mut self, source: Entity<'_>) -> Result<()> {
        let support = source.follow("ADVANCED_FACE", 2)?;
        let sense = if source.flag("ADVANCED_FACE", 3)? {
            Sense::Forward
        } else {
            Sense::Reverse
        };
        if support.is_spline_surface()? || support.find("SURFACE_OF_REVOLUTION")?.is_some() {
            return self.spline_solid_face(source, support, sense);
        }
        let surface = if support.find("CYLINDRICAL_SURFACE")?.is_some() {
            let (frame, radius) = support.round_parameters("CYLINDRICAL_SURFACE", self.unit)?;
            Surface::cylinder(frame, radius)
                .map_err(|_| support.problem(Problem::Expected("cylinder")))?
        } else if support.find("SPHERICAL_SURFACE")?.is_some() {
            let (frame, radius) = support.round_parameters("SPHERICAL_SURFACE", self.unit)?;
            Surface::sphere(frame, radius)
                .map_err(|_| support.problem(Problem::Expected("sphere")))?
        } else if support.find("TOROIDAL_SURFACE")?.is_some() {
            let (frame, major) = support.round_parameters("TOROIDAL_SURFACE", self.unit)?;
            let minor = support
                .arg("TOROIDAL_SURFACE", 3)?
                .text()
                .parse::<f64>()
                .unwrap_or(0.)
                * self.unit;
            Surface::torus(frame, major, minor).map_err(|_| {
                support.problem(Problem::Expected("ring torus with major > minor > 0"))
            })?
        } else if support.find("CONICAL_SURFACE")?.is_some() {
            self.angular_chart = true;
            support.cone(self.unit)?
        } else if support.find("PLANE")?.is_some() {
            Surface::plane(support.follow("PLANE", 1)?.frame(self.unit)?)
                .map_err(|_| support.problem(Problem::Axes))?
        } else {
            return Err(support.problem(Problem::Expected(
                "plane, cylinder, cone, sphere, ring torus or spline surface",
            )));
        };
        let bounds = source.arg("ADVANCED_FACE", 1)?;
        let n = bounds.children().len();
        if bounds.kind() != Kind::List || n == 0 {
            return Err(source.problem(Problem::Expected("face bounds")));
        }
        if n > self.remaining {
            return Err(source.problem(Problem::Expected("coedge budget")));
        }
        if n == 1 && matches!(surface, Surface::Torus(_)) {
            let (_, boundary) = source
                .resolve(bounds.children().next().unwrap())?
                .bound_loop()?;
            if boundary.find("VERTEX_LOOP")?.is_some() {
                return self.vertex_torus(
                    source,
                    surface,
                    sense,
                    boundary.follow("VERTEX_LOOP", 1)?,
                );
            }
        }
        // A single parallel can bound the region up to a pole.
        // Leave multi-edge loops to the usual trim reader.
        let cap = n == 1 && matches!(surface, Surface::Cone(_) | Surface::Sphere(_)) && {
            let (_, boundary) = source
                .resolve(bounds.children().next().unwrap())?
                .bound_loop()?;
            if boundary.find("VERTEX_LOOP")?.is_some()
                && let Surface::Sphere(sphere) = &surface
            {
                return self.vertex_sphere(
                    source,
                    sphere,
                    sense,
                    boundary.follow("VERTEX_LOOP", 1)?,
                );
            }
            boundary.arg("EDGE_LOOP", 1)?.children().len() == 1
        };
        // Two single-circle bounds denote a band. An explicitly cut
        // cylinder can instead have an outer wire and one or more holes.
        let mut perforated = false;
        if n > 1 && matches!(surface, Surface::Cylinder(_)) {
            for value in bounds.children() {
                let bound = source.resolve(value)?;
                if bound.find("FACE_OUTER_BOUND")?.is_some() {
                    let (_, ring) = bound.bound_loop()?;
                    perforated = ring.arg("EDGE_LOOP", 1)?.children().len() > 1;
                    break;
                }
            }
        }
        if cap
            || (n == 2
                && !perforated
                && matches!(
                    surface,
                    Surface::Cylinder(_) | Surface::Cone(_) | Surface::Sphere(_)
                ))
        {
            return self.circular_band(source, support, surface, sense, bounds);
        }
        if n > 1 && !perforated && !matches!(surface, Surface::Plane(_)) {
            return Err(source.problem(Problem::Expected("one periodic boundary loop")));
        }
        let mut surface = surface;
        if let Surface::Sphere(sphere) = &surface {
            let (_, ring) = source
                .resolve(bounds.children().next().unwrap())?
                .bound_loop()?;
            if let Some(chart) = self.sphere_chart(support, ring, sphere)? {
                surface = chart;
            }
        }
        let mut loops = Vec::with_capacity(n);
        let trim_start = self.parts.trims.len();
        let mut outer = None;
        let mut extent = [[f64::INFINITY, f64::NEG_INFINITY]; 2];
        for value in bounds.children() {
            let bound = source.resolve(value)?;
            if bound.find("FACE_OUTER_BOUND")?.is_some() && outer.replace(loops.len()).is_some() {
                return Err(bound.problem(Problem::Ambiguous("outer bound")));
            }
            loops.push(self.boundary_loop(bound, source, sense, support, &surface, &mut extent)?);
        }
        if n > 1 {
            let i = outer
                .or_else(|| self.infer_outer(&self.parts.trims[trim_start..], sense))
                .ok_or_else(|| source.problem(Problem::Expected("unambiguous outer bound")))?;
            if perforated {
                extent[0] = round::lift_holes(&mut self.parts.trims[trim_start..], i, source)?;
            }
            loops[..=i].rotate_right(1);
        }
        let interval = |[lo, hi]: [f64; 2]| {
            ParameterRange::new(lo, hi)
                .map_err(|_| source.problem(Problem::Expected("finite face extent")))
        };
        let domain = ParameterDomain {
            u: interval(extent[0])?,
            v: interval(extent[1])?,
        };
        self.parts.faces.push(Face {
            surface,
            domain,
            sense,
            loops,
            role: source.number(),
        });
        Ok(())
    }

    // Some writers use FACE_BOUND throughout. Only choose a candidate
    // when exactly one ring winds with the face. Native validation checks
    // simplicity, separation and nesting independently.
    fn infer_outer(&self, trims: &[LoopTrims], sense: Sense) -> Option<usize> {
        let mut outer = None;
        for (i, trim) in trims.iter().enumerate() {
            let curves = trim.curves.as_slice();
            let uses = &self.parts.loops[trim.loop_id.index()].coedges;
            let det = |a: [f64; 2], b: [f64; 2]| a[0] * b[1] - a[1] * b[0];
            let sign = |co: &Coedge| if co.reversed { -1. } else { 1. };
            // Integrate x dy - y dx around the directed loop. A conic
            // contributes the translation of its chord and the signed
            // sector swept by its two basis vectors.
            let base = curves.first()?.evaluate(0.)?;
            let relative = |p: [f64; 2]| [p[0] - base[0], p[1] - base[1]];
            let mut area = 0.;
            for (curve, co) in curves.iter().zip(uses) {
                let term = match curve {
                    TrimCurve::Line { start, end } => det(relative(*start), relative(*end)),
                    TrimCurve::Harmonic {
                        origin,
                        linear,
                        cosine,
                        sine,
                        range,
                    } if *linear == [0.; 2] => {
                        let a = curve.evaluate(0.)?;
                        let b = curve.evaluate(1.)?;
                        det(relative(*origin), [b[0] - a[0], b[1] - a[1]])
                            + range.span() * det(*cosine, *sine)
                    }
                    _ => return None,
                };
                area += sign(co) * term;
            }
            if !area.is_finite() || area == 0. {
                return None;
            }
            if area * sense.sign() > 0. && outer.replace(i).is_some() {
                return None;
            }
        }
        outer
    }

    fn circular_band(
        &mut self,
        source: Entity<'_>,
        support: Entity<'_>,
        surface: Surface,
        sense: Sense,
        bounds: crate::Value<'_>,
    ) -> Result<()> {
        self.remaining = self
            .remaining
            .checked_sub(2)
            .ok_or_else(|| source.problem(Problem::Expected("coedge budget")))?;
        let mut outer = false;
        let mut first = None;
        let mut second = None;
        let mut pole = None;
        let mut inferred_chart = true;
        for value in bounds.children() {
            let bound = source.resolve(value)?;
            if bound.find("FACE_OUTER_BOUND")?.is_some() && core::mem::replace(&mut outer, true) {
                return Err(bound.problem(Problem::Ambiguous("outer bound")));
            }
            let (forward, boundary) = bound.bound_loop()?;
            if boundary.find("VERTEX_LOOP")?.is_some() {
                pole = Some(boundary.follow("VERTEX_LOOP", 1)?);
                continue;
            }
            let list = self.edge_list(boundary)?;
            if list.children().len() != 1 {
                return Err(boundary.problem(Problem::Expected("one closed circle per rim")));
            }
            let oriented = boundary.resolve(list.children().next().unwrap())?;
            let (co, _, chart, same) = self.edge_use(oriented, support, forward)?;
            // Rebuilding a wall must never hide a bad authored pcurve.
            if !matches!(chart, Chart::Projected) {
                inferred_chart = false;
                self.angular_chart = true;
                let projected =
                    self.project(support, &surface, &self.parts.edges[co.edge.index()])?;
                let trim = chart.trim(self, &surface, co.edge, same, projected)?;
                let edge = &self.parts.edges[co.edge.index()];
                let (curve, range) = edge.regular().unwrap();
                if !trim
                    .correspondence_bound(&surface, curve, range)
                    .is_some_and(|gap| gap <= self.max_gap)
                {
                    return Err(DataError {
                        source: edge.role,
                        problem: Problem::Expected("rim pcurve within tolerance"),
                    });
                }
            }
            if first.is_none() {
                first = Some(co);
            } else {
                second = Some(co);
            }
        }
        let first = first.ok_or_else(|| source.problem(Problem::Expected("circular rim")))?;
        // A sphere's polar axis is arbitrary unless a pcurve uses it.
        // Make the first circle a parallel before choosing a pole or
        // meridian. The band still checks both complete rim curves.
        let mut surface = surface;
        if inferred_chart
            && let Surface::Sphere(sphere) = &surface
            && let Some((Curve::Circle(circle), _)) = self.parts.edges[first.edge.index()].regular()
        {
            let mut frame = circle.frame();
            for (row, original) in frame.rows.iter_mut().zip(sphere.frame().rows) {
                row[3] = original[3];
            }
            surface = Surface::sphere(frame, sphere.radius())
                .map_err(|_| support.problem(Problem::Axes))?;
        }
        let second = match second {
            Some(co) => co,
            None => self.pole(source, &surface, sense, first, pole)?,
        };
        self.finish_band(
            surface,
            sense,
            [first, second],
            source.number(),
            inferred_chart,
        )
    }

    fn finish_band(
        &mut self,
        surface: Surface,
        sense: Sense,
        rims: [Coedge; 2],
        role: u64,
        inferred_chart: bool,
    ) -> Result<()> {
        use exedra_analytic::body::CircularBandError as Error;
        self.band(surface, sense, rims, role, inferred_chart)
            .map_err(|err| {
                let (source, what) = match err {
                    Error::InvalidRim(e) => (
                        self.parts.edges[e.index()].role,
                        "one closed circle per rim",
                    ),
                    Error::Winding(e) => (
                        self.parts.edges[e.index()].role,
                        "rim winding consistent with the face",
                    ),
                    Error::Correspondence(e) if self.parts.edges[e.index()].is_collapsed() => (
                        self.vertex_sources[self.parts.edges[e.index()].start.index()],
                        "vertex on the surface pole within tolerance",
                    ),
                    Error::Correspondence(e) => (
                        self.parts.edges[e.index()].role,
                        "circular rims sharing a meridian within tolerance",
                    ),
                    Error::Height => (role, "distinct rim heights"),
                    Error::InvalidInput => (role, "valid circular band policy"),
                    Error::Capacity => (role, "32-bit table index"),
                };
                DataError {
                    source,
                    problem: Problem::Expected(what),
                }
            })?;
        self.loop_sources.push(role);
        Ok(())
    }

    fn pole(
        &mut self,
        source: Entity<'_>,
        surface: &Surface,
        sense: Sense,
        rim: Coedge,
        point: Option<Entity<'_>>,
    ) -> Result<Coedge> {
        let (upper, position) = match surface {
            // STEP semi-angles are positive, so the apex is the lower rim.
            Surface::Cone(cone) => (false, cone.apex_point()),
            Surface::Sphere(sphere) => {
                let edge = &self.parts.edges[rim.edge.index()];
                let (curve, range) = edge.regular().unwrap();
                let Some(TrimCurve::Line { start, end }) =
                    TrimCurve::from_conic(surface, curve, range)
                else {
                    return Err(DataError {
                        source: edge.role,
                        problem: Problem::Expected("spherical parallel"),
                    });
                };
                // A forward traversal of the bottom of a forward face
                // increases longitude. The opposite side ends at the north pole.
                let increases = (end[0] > start[0]) != rim.reversed;
                let north = increases == (sense == Sense::Forward);
                let z = if north {
                    sphere.radius()
                } else {
                    -sphere.radius()
                };
                (north, Some(sphere.frame().transform_point([0., 0., z])))
            }
            _ => return Err(source.problem(Problem::Expected("support with a pole"))),
        };
        let vertex = match point {
            Some(point) => self.vertex(point)?,
            None => self.pole_vertex(
                source,
                position.ok_or_else(|| source.problem(Problem::Expected("finite pole")))?,
            )?,
        };
        self.collapsed_rim(source, vertex, upper == (sense == Sense::Forward))
    }

    fn pole_vertex(&mut self, source: Entity<'_>, position: [f64; 3]) -> Result<VertexId> {
        let id = VertexId(index(source, self.parts.vertices.len())?);
        self.parts.vertices.push(position);
        self.vertex_sources.push(source.number());
        Ok(id)
    }

    fn collapsed_rim(
        &mut self,
        source: Entity<'_>,
        vertex: VertexId,
        reversed: bool,
    ) -> Result<Coedge> {
        self.remaining = self
            .remaining
            .checked_sub(1)
            .ok_or_else(|| source.problem(Problem::Expected("coedge budget")))?;
        let edge = EdgeId(index(source, self.parts.edges.len())?);
        self.parts
            .edges
            .push(Edge::collapsed(vertex, source.number()));
        Ok(Coedge { edge, reversed })
    }

    fn edge_list<'a>(&mut self, boundary: Entity<'a>) -> Result<crate::Value<'a>> {
        let list = boundary.arg("EDGE_LOOP", 1)?;
        let count = list.children().len();
        if list.kind() != Kind::List || count == 0 {
            return Err(boundary.problem(Problem::Expected("edge loop")));
        }
        self.remaining = self
            .remaining
            .checked_sub(count)
            .ok_or_else(|| boundary.problem(Problem::Expected("coedge budget")))?;
        Ok(list)
    }

    fn edge_use<'a>(
        &mut self,
        oriented: Entity<'a>,
        support: Entity<'a>,
        forward: bool,
    ) -> Result<(Coedge, Entity<'a>, Chart<'a>, bool)> {
        if oriented.arg("ORIENTED_EDGE", 1)?.kind() != Kind::Derived
            || oriented.arg("ORIENTED_EDGE", 2)?.kind() != Kind::Derived
        {
            return Err(oriented.problem(Problem::Expected("derived edge endpoints")));
        }
        let source_edge = oriented.follow("ORIENTED_EDGE", 3)?;
        let same = source_edge.flag("EDGE_CURVE", 4)?;
        let geometry = source_edge.follow("EDGE_CURVE", 3)?;
        let (curve, chart) = geometry.edge_geometry(support)?;
        let edge = self.edge(
            source_edge,
            curve,
            same,
            geometry.number() == curve.number(),
        )?;
        let reversed = oriented.flag("ORIENTED_EDGE", 4)? != forward;
        Ok((Coedge { edge, reversed }, curve, chart, same))
    }

    fn boundary_loop(
        &mut self,
        bound: Entity<'_>,
        face: Entity<'_>,
        sense: Sense,
        support: Entity<'_>,
        surface: &Surface,
        extent: &mut [[f64; 2]; 2],
    ) -> Result<LoopId> {
        let (forward, boundary) = bound.bound_loop()?;
        let list = self.edge_list(boundary)?;
        let count = list.children().len();
        let mut coedges = Vec::with_capacity(count);
        let mut curves = Vec::with_capacity(count);

        let mut seams = [None; 2];
        let mut projected_only = true;
        let mut projected_lines = true;
        let mut cylinder_lines = matches!(surface, Surface::Cylinder(_));
        for item in list.children() {
            let oriented = boundary.resolve(item)?;
            let (co, curve, chart, same) = self.edge_use(oriented, support, forward)?;
            projected_only &= matches!(chart, Chart::Projected);
            if cylinder_lines && let Chart::Explicit(p) = chart {
                cylinder_lines = p.find("LINE")?.is_some();
            }
            let edge = co.edge;
            coedges.push(co);
            self.angular_chart |=
                surface.periods()[0].is_some() && !matches!(chart, Chart::Projected);
            let e = &self.parts.edges[edge.index()];
            if matches!(e.regular(), Some((Curve::Line(_), _))) {
                projected_lines &= matches!(chart, Chart::Projected);
            }
            if let Some((source @ Curve::Nurbs(n), range)) = e.regular() {
                if let Surface::Plane(plane) = surface {
                    curves.push(chart.spline_trim(
                        || {
                            TrimCurve::from_planar_nurbs_with_vertices(
                                plane,
                                n,
                                [e.start, e.end].map(|v| self.parts.vertices[v.index()]),
                            )
                            .map_err(|_| {
                                curve.problem(Problem::Expected("planar spline projection"))
                            })
                        },
                        curve,
                        n,
                        same,
                        self.unit,
                        &mut self.spline_work,
                    )?);
                    continue;
                }
                if let (Surface::Cylinder(_), Chart::Explicit(p)) = (surface, chart) {
                    curves.push(p.spline_pcurve([1., self.unit], same, &mut self.spline_work)?);
                    continue;
                }
                if !matches!(
                    surface,
                    Surface::Cylinder(_) | Surface::Cone(_) | Surface::Torus(_)
                ) || !matches!(chart, Chart::Projected)
                {
                    return Err(curve.problem(Problem::Expected(
                        "planar spline or projected cylinder, cone or torus trim",
                    )));
                }
                spline::charge(
                    curve,
                    &mut self.spline_work,
                    n.curve().points().len(),
                    n.curve().order(),
                )?;
                // Establish the entire directed sweep before choosing a
                // chart copy. Endpoints alone can choose the shorter arc
                // when the spline actually takes the long way around.
                if let Some(rim) =
                    TrimCurve::from_revolved_nurbs(surface, source, range, self.max_gap)
                {
                    curves.push(rim);
                    continue;
                }
                // Preserve exact generators as chart splines. An edge
                // tangent to a generator can still move in both coordinates.
                if !matches!(surface, Surface::Torus(_))
                    && let Some(uv) = surface.parameters(self.parts.vertices[e.start.index()])
                    && let Some(generator) =
                        TrimCurve::from_generator_nurbs(surface, uv[0], n, range)
                    && generator
                        .correspondence_bound(surface, source, range)
                        .is_some_and(|gap| gap <= self.max_gap)
                {
                    curves.push(generator);
                    continue;
                }
                let trim = TrimCurve::from_projected_nurbs(surface, source, range, self.max_gap)
                    .ok_or(DataError {
                        source: e.role,
                        problem: Problem::Expected("continuous spline projection within tolerance"),
                    })?;
                curves.push(trim);
                continue;
            }
            if let (Surface::Sphere(_), Chart::Explicit(p), Some((Curve::Circle(_), _))) =
                (surface, chart, e.regular())
                && p.find(spline::KNOTS)?.is_some()
            {
                curves.push(p.sphere_meridian(same, &mut self.spline_work)?);
                continue;
            }
            let projected = if matches!(chart, Chart::Projected)
                && let Some((conic, range)) = e.regular()
                && matches!(
                    (surface, conic),
                    (Surface::Sphere(_), Curve::Circle(_))
                        | (Surface::Cone(_), Curve::Ellipse(_))
                        | (Surface::Cylinder(_), Curve::Circle(_) | Curve::Ellipse(_))
                ) {
                round::section(
                    support,
                    surface,
                    conic,
                    range,
                    [e.start, e.end].map(|v| self.parts.vertices[v.index()]),
                    self.max_gap,
                    &mut self.spline_work,
                )?
            } else {
                self.project(support, surface, e)?
            };
            if matches!(chart, Chart::Seam(..)) {
                let axis = match projected {
                    TrimCurve::Line { start, end } if start[0] != end[0] => 1,
                    _ => 0,
                };
                if seams[axis].replace(edge).is_some_and(|old| old != edge) {
                    return Err(oriented.problem(Problem::Expected("one seam per parameter")));
                }
            }
            curves.push(chart.trim(self, surface, edge, same, projected)?);
        }
        for id in seams.into_iter().flatten() {
            if coedges.iter().filter(|coedge| coedge.edge == id).count() != 2 {
                return Err(boundary.problem(Problem::Expected("two uses of the seam")));
            }
        }
        if !forward {
            coedges.reverse();
            curves.reverse();
        }
        if projected_only {
            self.join_rims(surface, boundary, &coedges, &mut curves)?;
        }
        let loop_id = LoopId(index(boundary, self.parts.loops.len())?);
        // A pole changes longitude without moving the vertex. Establish
        // both chart copies before ordinary periodic unwrapping can join them.
        let cap = projected_only && self.polar_cap(face, surface, &mut coedges, &mut curves)?;
        if !cap {
            for (axis, period) in surface.periods().iter().enumerate() {
                if period.is_some() {
                    round::unwrap_loop(&mut curves, &coedges, boundary, axis)?;
                }
            }
            if matches!(surface, Surface::Torus(_)) || (cylinder_lines && !projected_only) {
                round::join_coordinate_lines(&coedges, &mut curves);
            }
            if matches!(surface, Surface::Sphere(_)) && !projected_only {
                self.polar_corner(face, &mut coedges, &mut curves)?;
            }
            if !projected_only && projected_lines && matches!(surface, Surface::Plane(_)) {
                round::join_line_ends(
                    surface,
                    &self.parts.edges,
                    &coedges,
                    &mut curves,
                    self.max_gap,
                );
            }
            if projected_only {
                round::join_projected(
                    surface,
                    &self.parts.edges,
                    &coedges,
                    &mut curves,
                    self.max_gap,
                );
                if matches!(surface, Surface::Plane(_)) {
                    self.join_planar_splines(surface, boundary, &coedges, &mut curves)?;
                } else if matches!(surface, Surface::Sphere(_)) {
                    self.polar_pair(face, sense, &mut coedges, &mut curves)?;
                }
            }
        }
        for curve in &curves {
            let bounds = curve
                .bounds()
                .ok_or_else(|| boundary.problem(Problem::NonFinite))?;
            for (e, [lo, hi]) in extent.iter_mut().zip(bounds) {
                e[0] = e[0].min(lo);
                e[1] = e[1].max(hi);
            }
        }
        self.parts.loops.push(BoundaryLoop { coedges });
        self.parts.trims.push(LoopTrims { loop_id, curves });
        self.loop_sources.push(face.number());
        Ok(loop_id)
    }

    fn project(&self, support: Entity<'_>, surface: &Surface, e: &Edge<u64>) -> Result<TrimCurve> {
        let (curve, range) = e.regular().expect("only regular STEP edges");
        if matches!(curve, Curve::Circle(_) | Curve::Ellipse(_)) {
            return TrimCurve::from_conic(surface, curve, range)
                .ok_or_else(|| support.problem(Problem::Expected("conic on support")));
        }
        if matches!(surface, Surface::Torus(_)) {
            return Err(support.problem(Problem::Expected("circular torus section")));
        }
        let points = [e.start, e.end].map(|id| self.parts.vertices[id.index()]);
        let [a, b] = points.map(|p| surface.parameters(p));
        let invalid = || support.problem(Problem::NonFinite);
        let (start, mut end) = match (surface, a, b) {
            (_, Some(a), Some(b)) => (a, b),
            (Surface::Cone(cone), Some(p), None) | (Surface::Cone(cone), None, Some(p)) => {
                // Only the regular end supplies longitude at a cone tip.
                let apex = cone.apex_point().ok_or_else(invalid)?;
                let point = points[usize::from(b.is_none())];
                if exedra_math::norm(sub(point, apex)) > self.max_gap {
                    return Err(
                        support.problem(Problem::Expected("generator endpoint at cone apex"))
                    );
                }
                let tip = [p[0], cone.apex_parameter().ok_or_else(invalid)?];
                if a.is_none() { (tip, p) } else { (p, tip) }
            }
            _ => return Err(invalid()),
        };
        if matches!(surface, Surface::Cylinder(_) | Surface::Cone(_)) {
            // A straight generator is constant in the angular coordinate. Body
            // validation checks the entire segment against the support.
            end[0] = start[0];
        }
        Ok(TrimCurve::Line { start, end })
    }
}

fn index(entity: Entity<'_>, n: usize) -> Result<u32> {
    u32::try_from(n).map_err(|_| entity.problem(Problem::Expected("32-bit table index")))
}

#[test]
fn a_diameter_and_semicircle_can_bound_an_unlabelled_outer_loop() {
    use alloc::vec;
    use core::f64::consts::{PI, TAU};
    let mut reader = Reader::default();
    let coedge = |edge, reversed| Coedge {
        edge: EdgeId(edge),
        reversed,
    };
    reader.parts.loops.push(BoundaryLoop {
        coedges: vec![coedge(0, true)],
    });
    reader.parts.loops.push(BoundaryLoop {
        coedges: vec![coedge(1, false), coedge(2, false)],
    });
    let arc = |origin, radius: f64, angle| TrimCurve::Harmonic {
        origin,
        linear: [0.; 2],
        cosine: [radius, 0.],
        sine: [0., radius],
        range: ParameterRange::new(0., angle).unwrap(),
    };
    let trims = [
        LoopTrims {
            loop_id: LoopId(0),
            curves: vec![arc([0., 1.], 0.25, TAU)],
        },
        LoopTrims {
            loop_id: LoopId(1),
            curves: vec![
                arc([0., 0.], 2., PI),
                TrimCurve::Line {
                    start: [-2., 0.],
                    end: [2., 0.],
                },
            ],
        },
    ];
    assert_eq!(reader.infer_outer(&trims, Sense::Forward), Some(1));
    reader.parts.loops[0].coedges[0].reversed = false;
    assert_eq!(reader.infer_outer(&trims, Sense::Forward), None);
}
