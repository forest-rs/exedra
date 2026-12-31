// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Independent checks beyond local curve/support agreement.
//!
//! [`Body::validate_boundary`] checks oriented edge pairing, unique loop ownership
//! and connected vertex links, then checks supported face trim arrangements.
//! Its report distinguishes unsupported arrangements from checked ones. Neither
//! this report nor closed incidence proves that distant faces do not intersect,
//! or that nested shells bound correctly oriented material. No mesh is created.

mod contact;
mod convex;
mod section;
pub(crate) mod spline;
#[cfg(test)]
mod tests;
mod topology;
mod trims;
pub use contact::{PolygonContact, PolygonContactError, PolygonContacts};
pub use convex::{ConvexSolidError, ConvexSolidReport};
pub use section::{SectionContact, SectionContactError, SectionContacts};
pub use spline::{
    SplineBoundary, SplineBoundaryError, SplineSample, SplineSide, SplineSpan, SplineTrace,
    validate_spline_boundary,
};
pub(crate) use trims::{inferred_planar_trim, separate_turns, separated_cylinder_rims};

use crate::body::{
    Body, BodyError, EdgeId, FaceId, LoopId, ValidationPolicy, ValidationReport, VertexId,
};
use alloc::vec::Vec;

/// Geometric agreement, chart separation and work limits for boundary inspection.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct BoundaryValidationPolicy {
    /// Maximum local 3D support/correspondence gap, in model units.
    pub max_gap: f64,
    /// Cumulative source proof work for geometry admission per boundary check.
    /// Defaults to one million units. Independent of the 65,536-control limit.
    pub max_source_work: u64,
    /// Strict minimum separation in native chart units for checked arrangements.
    /// Cylinder U is radians and V is a model length; no texture UVs are involved.
    pub chart_separation: f64,
    /// Maximum edge occurrences admitted before allocating topology scratch.
    /// The combined native-table scratch count is also limited to four times
    /// this value, including detached entries that retain historic identities.
    pub max_coedges: usize,
    /// Maximum pair work per phase. Reserve initial arrangements before
    /// checking faces and charge optional refinements against the remainder.
    /// Full clamped planar splines charge one segment per nonempty span.
    /// Also limits the convex certificate's vertex-pair/halfspace checks.
    pub max_pair_tests: usize,
}
impl Default for BoundaryValidationPolicy {
    fn default() -> Self {
        Self {
            max_gap: 1e-9,
            max_source_work: crate::geometry::SourceBudget::DEFAULT_WORK,
            chart_separation: 1e-8,
            max_coedges: 1_000_000,
            max_pair_tests: 10_000_000,
        }
    }
}

/// A continuous face-arrangement proof used by this inspection.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum TrimProof {
    /// Full natural spline rectangle, including any matched seams or poles.
    SplineRectangle,
    /// Two opposite natural rails joined by separated transverse graphs.
    SplineStrip,
    /// Planar lines and exact rational Bezier spans checked as one profile.
    PlanarBezier,
    /// One full ellipse and an angularly ordered planar loop with disjoint radial ranges.
    PolarNesting,
    /// Straight chart loops checked for winding, crossings, separation and nesting.
    Polygon,
    /// Planar polygons, full ellipses and outlines combining elliptic arcs,
    /// lines and monotone splines, including holes checked by whole-curve bounds.
    PlanarEllipses,
    /// One cylinder chart bounded by two separated height graphs and two seams.
    /// The graphs may combine harmonic segments and monotone spline projections.
    CylindricalGraphs,
    /// Two ordered rims separated in V with paired seam uses a turn apart.
    /// A cylinder may also have axial openings, including one through the cut.
    PeriodicBand,
    /// A projected spline or harmonic rim and its chord on a cylinder or cone.
    /// A constant-height chord can close several consecutive rim edges.
    RimSegment,
    /// A single chart loop of monotone pieces with disjoint convex hulls except at joins.
    SeparatedHulls,
}

/// Why a valid local boundary did not receive an arrangement certificate.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum UnsupportedTrim {
    /// Nonplanar face has no complete explicit chart correspondence.
    MissingChart,
    /// The chart curve family or loop combination is outside the checked subset.
    CurveFamily,
    /// Bounds could not prove strict separation; this does not establish a crossing.
    SeparationUnresolved,
    /// Finite arithmetic cannot resolve the requested strict separation.
    NumericLimit,
}

/// Arrangement evidence for one face; unsupported never means valid.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum TrimValidation {
    /// Complete arrangement check succeeded using a continuous proof.
    Certified(TrimProof),
    /// Local support validation succeeded, but arrangement validity remains unknown.
    Unsupported(UnsupportedTrim),
}

/// One connected component of the topological boundary.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct BoundaryShell {
    /// Native face identities in this component.
    pub faces: Vec<FaceId>,
    /// Distinct used native vertices.
    pub vertices: usize,
    /// Used noncollapsed edges; closed curves count as one edge.
    pub regular_edges: usize,
    /// Euler characteristic including inner face loops and collapsed poles.
    pub euler_characteristic: i64,
}

/// Checked topology and face-by-face arrangement evidence, never a global solid claim.
#[derive(Clone, Debug, PartialEq)]
pub struct BoundaryValidationReport {
    /// Existing local incidence and complete support/correspondence evidence.
    pub geometry: ValidationReport,
    /// Connected boundary components, in first-face order.
    pub shells: Vec<BoundaryShell>,
    /// Arrangement status indexed by native face ID.
    pub face_trims: Vec<TrimValidation>,
    /// Actual used regular and collapsed edge occurrences.
    pub coedges: usize,
    /// Conservative trim-pair count, including arc refinements, aperture
    /// control pairs and exact Bezier spans.
    pub pair_test_bound: usize,
}
impl BoundaryValidationReport {
    /// Whether every face received an arrangement certificate.
    /// This still does not certify distant face intersections or shell containment.
    #[must_use]
    pub fn all_trims_checked(&self) -> bool {
        self.face_trims
            .iter()
            .all(|status| matches!(status, TrimValidation::Certified(_)))
    }
}

/// A demonstrated local boundary violation or explicit work refusal.
#[derive(Clone, Debug, PartialEq)]
pub enum BoundaryValidationError {
    /// Invalid nonfinite/nonpositive separation or zero work budget.
    InvalidPolicy,
    /// Existing local support, references or explicit correspondence failed.
    Geometry(BodyError),
    /// Empty bodies do not represent a closed boundary.
    Empty,
    /// Work was refused before the associated expensive checks.
    WorkLimit {
        /// Required work, absent when its count overflowed.
        required: Option<usize>,
        /// Caller limit.
        maximum: usize,
    },
    /// A used loop must have exactly one owning face.
    LoopOwnership {
        /// Native loop.
        loop_id: LoopId,
        /// Number of owning faces.
        owners: usize,
    },
    /// A used regular edge needs one occurrence in each direction.
    EdgeIncidence {
        /// Native edge.
        edge: EdgeId,
        /// Forward/reversed occurrence counts.
        uses: [usize; 2],
    },
    /// A vertex's local edge-end link has multiple disconnected cycles.
    DisconnectedVertexLink {
        /// Pinched native vertex.
        vertex: VertexId,
    },
    /// A loop consisting entirely of collapsed boundaries does not bound a face.
    CollapsedLoop {
        /// Owning face.
        face: FaceId,
        /// Degenerate loop.
        loop_id: LoopId,
    },
    /// A chart profile has wrong winding, contact or invalid nesting.
    PolygonArrangement {
        /// Native face.
        face: FaceId,
        /// Structured profile-arrangement diagnosis.
        error: exedra_curves::profile::ProfileError,
    },
    /// A chart loop has a collapsed or otherwise invalid affine segment chain.
    ChartLoop {
        /// Native face.
        face: FaceId,
        /// Structured loop diagnosis.
        error: exedra_curves::profile::LoopError,
    },
    /// An inferred legacy planar trim lies outside its declared face domain.
    ChartDomain {
        /// Native face.
        face: FaceId,
        /// Boundary loop excluded by the face domain.
        loop_id: LoopId,
    },
    /// A supported chart loop has the wrong traversal.
    Winding {
        /// Native face.
        face: FaceId,
        /// Offending loop.
        loop_id: LoopId,
    },
    /// A hole lies outside the outer boundary or inside another hole.
    HoleContainment {
        /// Native face.
        face: FaceId,
        /// Offending inner loop.
        loop_id: LoopId,
    },
    /// A whole harmonic cylinder band has no strictly positive axial width.
    CylinderWidth {
        /// Native face.
        face: FaceId,
        /// Conservative minimum upper-minus-lower height.
        minimum: f64,
    },
}
impl core::fmt::Display for BoundaryValidationError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "analytic boundary validation: {self:?}")
    }
}
impl core::error::Error for BoundaryValidationError {}

/// Outcome of checking local support, closed incidence and face arrangements.
/// Even a verified boundary may have intersections between distant faces.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BoundaryStatus {
    /// Every check in this scope has a certificate.
    Verified,
    /// No violation was found, but at least one arrangement lacks a proof.
    Unverified,
    /// At least one boundary requirement failed under the supplied policy.
    Invalid,
}

/// Diagnostic evidence from [`Body::inspect_boundary`].
///
/// Check [`Self::status`] before interpreting the results. Successful
/// inspection means the checks ran, even when they found violations.
#[derive(Clone, Debug, PartialEq)]
pub struct BoundaryInspection {
    /// Local geometric agreement, a prerequisite for further checks.
    pub geometry: ValidationReport,
    /// Connected components. Empty if the topology check failed.
    pub shells: Vec<BoundaryShell>,
    /// Indexed by native face ID. A missing entry means that face failed
    /// with a corresponding error in [`Self::violations`]. An unsupported
    /// arrangement retains its reason in [`TrimValidation::Unsupported`].
    pub face_trims: Vec<Option<TrimValidation>>,
    /// Topology findings followed by at most one arrangement error per face.
    pub violations: Vec<BoundaryValidationError>,
    /// Conservative trim-pair work, including arc refinements and aperture checks.
    pub pair_test_bound: usize,
}

impl BoundaryInspection {
    /// Summarize the evidence. A known violation takes precedence over unknowns.
    #[must_use]
    pub fn status(&self) -> BoundaryStatus {
        if !self.violations.is_empty() {
            BoundaryStatus::Invalid
        } else if self
            .face_trims
            .iter()
            .all(|t| matches!(t, Some(TrimValidation::Certified(_))))
        {
            BoundaryStatus::Verified
        } else {
            BoundaryStatus::Unverified
        }
    }
}

enum SplineCheck {
    Strip(f64),
    Polygon {
        rings: Vec<Vec<SplineTrace>>,
        clearance: f64,
    },
}

struct Admission {
    geometry: ValidationReport,
    coedges: usize,
    // Sparse, in face order. Ordinary rectangles need no extra storage.
    patches: Vec<(FaceId, SplineCheck)>,
}

struct ArrangementChecks<'a> {
    trims: Vec<Option<&'a crate::body::LoopTrims>>,
    pair_test_bound: usize,
}

pub(crate) struct IndexedBoundary<'a> {
    pub(crate) report: BoundaryValidationReport,
    pub(crate) trims: Vec<Option<&'a crate::body::LoopTrims>>,
}

impl<F, E> Body<F, E> {
    /// Checks a closed oriented 2-manifold boundary and supported face arrangements.
    ///
    /// Detached vertices/edges/loops remain permitted, as in [`Self::validate`].
    /// Used loops have one owner; used regular edges pair in opposite directions;
    /// each used vertex has one connected edge-end link. Periodic seams and
    /// certified collapsed poles retain their ordinary native identities.
    /// Unsupported arrangements are explicit in the returned report. No claim
    /// is made about global self-intersection, outward shell orientation or material.
    ///
    /// # Errors
    /// Returns a demonstrated topology/arrangement violation or a work refusal.
    /// Geometry admission uses [`BoundaryValidationPolicy::max_source_work`]
    /// independently of the arrangement budget.
    pub fn validate_boundary(
        &self,
        policy: &BoundaryValidationPolicy,
    ) -> Result<BoundaryValidationReport, BoundaryValidationError> {
        self.validate_boundary_with_source_budget(
            policy,
            &mut crate::geometry::SourceBudget::with_work(policy.max_source_work),
        )
    }
    pub(crate) fn validate_boundary_with_source_budget(
        &self,
        policy: &BoundaryValidationPolicy,
        source_budget: &mut crate::geometry::SourceBudget,
    ) -> Result<BoundaryValidationReport, BoundaryValidationError> {
        Ok(self.indexed_boundary(policy, source_budget)?.report)
    }

    /// Inspect independent faults without modifying the body or creating a mesh.
    ///
    /// A loop ownership failure prevents reliable edge counts. A topology
    /// failure prevents shell construction. Each face can still be checked
    /// independently once local geometry has passed. Findings follow native
    /// traversal order and the same policy as [`Self::validate_boundary`].
    /// Use that method for fail-fast admission to modeling operations.
    ///
    /// # Errors
    /// Invalid policies, exhausted budgets and local geometry failures stop
    /// inspection. A refusal supplies no verdict about the entire boundary.
    pub fn inspect_boundary(
        &self,
        policy: &BoundaryValidationPolicy,
    ) -> Result<BoundaryInspection, BoundaryValidationError> {
        let Admission {
            geometry, patches, ..
        } = self.admit_boundary(
            policy,
            &mut crate::geometry::SourceBudget::with_work(policy.max_source_work),
            |_, _| {},
        )?;
        let mut violations = Vec::new();
        let shells = topology::check(self, |issue| {
            violations.push(issue);
            Ok(())
        })?;
        let mut checks = self.arrangement_checks(policy, &patches)?;
        let mut face_trims = Vec::with_capacity(self.faces().len());
        for i in 0..self.faces().len() {
            let face = FaceId(crate::usize_to_u32(i));
            match trims::check(self, face, policy, &mut checks, &patches) {
                Ok(status) => face_trims.push(Some(status)),
                Err(error) => {
                    violations.push(error);
                    face_trims.push(None);
                }
            }
        }
        Ok(BoundaryInspection {
            geometry,
            shells,
            face_trims,
            violations,
            pair_test_bound: checks.pair_test_bound,
        })
    }

    // Keep the verified loop index for downstream per-edge work when requested.
    pub(crate) fn indexed_boundary(
        &self,
        policy: &BoundaryValidationPolicy,
        source_budget: &mut crate::geometry::SourceBudget,
    ) -> Result<IndexedBoundary<'_>, BoundaryValidationError> {
        self.indexed_boundary_with_sides(policy, source_budget, |_, _| {})
    }

    fn indexed_boundary_with_sides(
        &self,
        policy: &BoundaryValidationPolicy,
        source_budget: &mut crate::geometry::SourceBudget,
        sides: impl FnMut(FaceId, &spline::Patch),
    ) -> Result<IndexedBoundary<'_>, BoundaryValidationError> {
        let Admission {
            geometry,
            coedges,
            patches,
        } = self.admit_boundary(policy, source_budget, sides)?;
        let shells = topology::check(self, Err)?;
        let mut checks = self.arrangement_checks(policy, &patches)?;
        let face_trims = (0..self.faces().len())
            .map(|i| {
                trims::check(
                    self,
                    FaceId(crate::usize_to_u32(i)),
                    policy,
                    &mut checks,
                    &patches,
                )
            })
            .collect::<Result<_, _>>()?;
        let report = BoundaryValidationReport {
            geometry,
            shells,
            face_trims,
            coedges,
            pair_test_bound: checks.pair_test_bound,
        };
        Ok(IndexedBoundary {
            report,
            trims: checks.trims,
        })
    }

    fn admit_boundary(
        &self,
        policy: &BoundaryValidationPolicy,
        source_budget: &mut crate::geometry::SourceBudget,
        mut sides: impl FnMut(FaceId, &spline::Patch),
    ) -> Result<Admission, BoundaryValidationError> {
        use BoundaryValidationError as Error;
        if !policy.max_gap.is_finite()
            || policy.max_gap < 0.0
            || !policy.chart_separation.is_finite()
            || policy.chart_separation <= 0.0
            || policy.max_coedges == 0
            || policy.max_pair_tests == 0
        {
            return Err(Error::InvalidPolicy);
        }
        let coedges = self
            .faces()
            .iter()
            .flat_map(|f| &f.loops)
            .try_fold(0_usize, |n, id| {
                n.checked_add(self.boundary_loop(*id).map_or(0, |l| l.coedges.len()))
            });
        if coedges.is_none_or(|n| n > policy.max_coedges) {
            return Err(Error::WorkLimit {
                required: coedges,
                maximum: policy.max_coedges,
            });
        }
        let scratch = self
            .edges()
            .len()
            .checked_mul(2)
            .and_then(|n| n.checked_add(self.vertices().len()))
            .and_then(|n| n.checked_add(self.loops().len()))
            .and_then(|n| {
                self.faces()
                    .len()
                    .checked_mul(2)
                    .and_then(|f| n.checked_add(f))
            });
        let maximum = policy.max_coedges.saturating_mul(4);
        if scratch.is_none_or(|n| n > maximum) {
            return Err(Error::WorkLimit {
                required: scratch,
                maximum,
            });
        }
        let mut patches = Vec::new();
        let geometry = self
            .validate_collecting_splines(
                &ValidationPolicy {
                    max_gap: policy.max_gap,
                },
                source_budget,
                |id, patch| {
                    sides(id, &patch);
                    match patch {
                        spline::Patch::Natural(boundary) => {
                            if let crate::geometry::Surface::Spline(net) =
                                &self.faces()[id.index()].surface
                                && let Some(width) = boundary.strip_separation(net)
                            {
                                patches.push((id, SplineCheck::Strip(width)));
                            }
                        }
                        spline::Patch::Trimmed { rings, clearance } => {
                            patches.push((id, SplineCheck::Polygon { rings, clearance }));
                        }
                    }
                },
            )
            .map_err(Error::Geometry)?;
        Ok(Admission {
            geometry,
            coedges: coedges.expect("bounded count"),
            patches,
        })
    }

    fn arrangement_checks(
        &self,
        policy: &BoundaryValidationPolicy,
        patches: &[(FaceId, SplineCheck)],
    ) -> Result<ArrangementChecks<'_>, BoundaryValidationError> {
        use BoundaryValidationError as Error;
        // One indexed view avoids rescanning/cloning every explicit trim table
        // for each face and occurrence in patterned machined bodies.
        let mut trim_index = alloc::vec![None; self.loops().len()];
        for record in self.trims() {
            trim_index[record.loop_id.index()] = Some(record);
        }
        let mut patches = patches.iter().peekable();
        let pair_test_bound =
            self.faces()
                .iter()
                .enumerate()
                .try_fold(0_usize, |sum, (i, face)| {
                    if let Some((_, SplineCheck::Polygon { rings, .. })) =
                        patches.next_if(|(id, _)| id.index() == i)
                    {
                        let n = rings.iter().try_fold(0_usize, |acc, ring| {
                            let count = ring
                                .iter()
                                .try_fold(0_usize, |n, t| n.checked_add(t.samples.len() - 1))?;
                            acc.checked_add(count.max(4))
                        })?;
                        return sum.checked_add(n.checked_mul(n)?);
                    }
                    let n = face.loops.iter().try_fold(0_usize, |n, &id| {
                        let count = if matches!(face.surface, crate::geometry::Surface::Plane(_)) {
                            trims::planar_work(self, id, trim_index[id.index()])?
                        } else if let Some(record) = trim_index[id.index()] {
                            trims::chart_work(record)?
                        } else {
                            self.loops()[id.index()].coedges.len()
                        };
                        n.checked_add(count.max(4))
                    })?;
                    n.checked_mul(n).and_then(|n| sum.checked_add(n))
                });
        if pair_test_bound.is_none_or(|n| n > policy.max_pair_tests) {
            return Err(Error::WorkLimit {
                required: pair_test_bound,
                maximum: policy.max_pair_tests,
            });
        }
        Ok(ArrangementChecks {
            trims: trim_index,
            pair_test_bound: pair_test_bound.expect("bounded count"),
        })
    }
}
