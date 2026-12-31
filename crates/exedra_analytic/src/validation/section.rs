// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

mod cone;
mod cylinder;
mod outline;
mod planar;
mod refine;
mod trace;
mod turn;
use crate::query::section::{Sweep, clip};

use super::{
    BoundaryValidationError, BoundaryValidationPolicy, TrimValidation, trims::PlanarRegion,
};
use crate::{
    body::{Body, EdgeId, FaceId, LoopTrims, TrimCurve, ValidationPolicy, VertexId},
    geometry::{
        Cylinder, FRAME_TOLERANCE, ParameterDomain, ParameterRange, Surface,
        intersection::AxialHarmonic,
    },
};
use alloc::{boxed::Box, collections::BTreeMap, vec::Vec};

/// Whole-section evidence on a pair of bounded native faces.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SectionContact {
    /// The bounded faces are disjoint.
    Separated,
    /// The entire contact is confined to this shared native vertex
    /// within the model gap. Coordinate coincidence alone is insufficient.
    SharedVertex(VertexId),
    /// All contact is confined to the model-gap neighborhoods of
    /// multiple shared native vertices. No connecting edge is implied.
    MultipleSharedVertices,
    /// All contact lies within the model gap of this shared curved edge.
    /// A rim can be a projected curve on a cone or cylinder or the
    /// retained portion of a natural spline side.
    SharedRim(EdgeId),
    /// All shared edges form one open chain traversed in opposite directions.
    /// All contact lies within the model gap of their union. No single edge
    /// is guaranteed to cover the section.
    SharedChain,
    /// The shared straight boundary edge covers the complete common section
    /// within the model gap. This does not guarantee constructible endpoints.
    SharedEdge(EdgeId),
    /// The faces cross along a section of positive length in both interiors.
    Crossing,
    /// Unsupported geometry, a partially clipped section or insufficient clearance.
    /// This never establishes separation.
    Unresolved,
}

/// Why a section query could not run.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SectionContactError {
    /// The pair repeats a face or refers outside the prepared body.
    InvalidPair([FaceId; 2]),
    /// Insufficient remaining work to test this pair.
    WorkLimit,
}
impl core::fmt::Display for SectionContactError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::InvalidPair(pair) => write!(f, "invalid section pair {pair:?}"),
            Self::WorkLimit => f.write_str("section contact budget exhausted"),
        }
    }
}
impl core::error::Error for SectionContactError {}

#[derive(Debug)]
enum Region {
    Plane(PlanarRegion),
    // These patches may bulge beyond their entire outlines.
    ChartOnly,
    Spline {
        edges: usize,
        controls: usize,
        sides: [Option<Rail>; 4],
    },
    Cone(CircularRegion),
    // Every certified cylinder has a bounding chart. Only some have
    // the two ordered rims required to establish a crossing.
    Cylinder(CircularRegion),
    Other,
}

// Maximum distance from the complete natural side that still leaves
// room for travel to the retained interval and its correspondence error.
#[derive(Clone, Copy, Debug)]
struct Rail {
    first: EdgeId,
    count: core::num::NonZeroU32,
    allowance: f64,
}

impl Rail {
    fn prepare(
        boundary: &super::SplineBoundary,
        net: &crate::geometry::NurbsSurface,
        index: usize,
        gap: f64,
    ) -> Option<Self> {
        let (first, count, factor) = match &boundary.sides[index] {
            super::SplineSide::Edge(co) => (co.edge, 1, 1.),
            super::SplineSide::Split(spans) => {
                let first = spans.first()?;
                let ends = [first.parameters[0], spans.last()?.parameters[1]];
                (
                    first.coedge.edge,
                    spans.len(),
                    boundary.rail_factor(net, index, ends)?,
                )
            }
            _ => return None,
        };
        Some(Self {
            first,
            count: core::num::NonZeroU32::new(u32::try_from(count).ok()?)?,
            allowance: ((gap - boundary.max_gap).next_down() / factor).next_down(),
        })
    }
}

#[derive(Debug)]
struct CircularRegion {
    band: Option<Box<Wall>>,
    edge_count: usize,
    spline_controls: usize,
}

impl Region {
    fn edge_count(&self) -> usize {
        match self {
            Self::Plane(p) => p.edge_count,
            Self::Cone(w) | Self::Cylinder(w) => w.edge_count,
            Self::Spline { edges, .. } => *edges,
            Self::ChartOnly | Self::Other => 0,
        }
    }

    // One pair test includes the four sides of a rectangular wall.
    fn boundary_work(&self) -> usize {
        match self {
            Self::Plane(p) => p.section_work,
            Self::Cone(w) | Self::Cylinder(w) => w
                .edge_count
                .saturating_sub(4)
                .saturating_add(w.spline_controls),
            Self::Spline {
                edges, controls, ..
            } => edges.saturating_add(*controls),
            Self::ChartOnly | Self::Other => 0,
        }
    }
}

// Both views enclose the axial limits over a whole turn. For a sector
// this deliberately includes azimuths outside the face. This is safe for
// separation, but two supporting profiles can cross outside either sector.
#[derive(Debug)]
struct Wall {
    boundaries: [AxialHarmonic; 2],
    rim_edges: [EdgeId; 2],
    max_gap: f64,
    sides: Option<[(f64, EdgeId); 2]>,
}

impl Wall {
    fn prepare<F, E>(
        body: &Body<F, E>,
        id: FaceId,
        trims: &[Option<&LoopTrims>],
        max_gap: f64,
    ) -> Option<Self> {
        let face = &body.faces()[id.index()];
        if matches!(face.surface, Surface::Cylinder(_))
            && let Ok(band) = body.cylindrical_band(id, &ValidationPolicy { max_gap })
        {
            return Some(Self {
                boundaries: band.boundaries(),
                rim_edges: band.rim_edges(),
                max_gap: band.max_gap(),
                sides: None,
            });
        }
        // The certified chart must be a single rectangle, with one edge
        // for each side. Do not infer a rectangle from its bounding box.
        let [ring] = face.loops.as_slice() else {
            return None;
        };
        let uses = &body.loops()[ring.index()].coedges;
        if uses.len() != 4 {
            return None;
        }
        let curves = &trims[ring.index()]?.curves;
        let mut corners = [[[0.; 2]; 2]; 4];
        let mut error = 0_f64;
        for ((pair, co), trim) in corners.iter_mut().zip(uses).zip(curves) {
            let TrimCurve::Line { start, end } = trim else {
                return None;
            };
            *pair = if co.reversed {
                [*end, *start]
            } else {
                [*start, *end]
            };
            let (curve, range) = body.edge(co.edge)?.regular()?;
            error = error.max(trim.correspondence_bound(&face.surface, curve, range)?);
        }
        let horizontal = |i: usize| corners[i][0][1] == corners[i][1][1];
        for (i, &[a, b]) in corners.iter().enumerate() {
            let next = (i + 1) % 4;
            if b != corners[next][0]
                || horizontal(i) == horizontal(next)
                || (!horizontal(i) && a[0] != b[0])
            {
                return None;
            }
        }
        let first = usize::from(!horizontal(0));
        let height = |i: usize| corners[i][0][1];
        let mut rims = [first, first + 2];
        if height(first) > height(first + 2) {
            rims.reverse();
        }
        let [lo, hi] = rims.map(height);
        let side = 1 - first;
        let mut sides = [side, side + 2].map(|i| (corners[i][0][0], uses[i].edge));
        if sides[0].0 > sides[1].0 {
            sides.reverse();
        }
        // A full chart has two uses of the same native seam. A
        // nearly full sector with distinct sides still needs both.
        let span = sides[1].0 - sides[0].0;
        let sides = if span == core::f64::consts::TAU && sides[0].1 == sides[1].1 {
            None
        } else if span < core::f64::consts::TAU && sides[0].1 != sides[1].1 {
            Some(sides)
        } else {
            return None;
        };
        Some(Self {
            boundaries: [
                AxialHarmonic::new(lo, 0., 0.).ok()?,
                AxialHarmonic::new(hi, 0., 0.).ok()?,
            ],
            rim_edges: rims.map(|i| uses[i].edge),
            max_gap: error,
            sides,
        })
    }
}

/// Repeated whole-section checks on a locally validated body.
///
/// For planes meeting cylinders or cones, preparation checks common
/// edges that cover a wall coordinate over all possible intersections.
/// The wall's height can exclude sectors beyond a trace, including
/// a spline terminating at a limiting circle. If every other possible
/// intersection is bounded by the gap to that edge, repeated queries
/// reuse that evidence. A shared edge alone proves no such bound.
/// A cylinder and cone can also share a rim when it spans the cylinder
/// in angle and each cylinder generator can meet the cone at most once.
///
/// Polygonal planes can cut rectangular cone and cylinder bands, including
/// sectors and full turns. The cone query excludes apex cuts. For cylinders,
/// the axial comparison covers the entire section. A shared rim
/// also requires the same native edge ID on a certified plane. Interior
/// crossings require polygonal or complete elliptic planar rings.
/// A disk enclosing the planar outline can also exclude a cylinder
/// chart, even when its support intersects the plane at a rim or
/// the outline contains spline trims. Disk overlap proves nothing.
/// Parallel cylinders can be separated by the radial range of either
/// complete chart, even with split sides or cutouts. Overlapping ranges
/// leave the pair unresolved unless stronger band evidence is available.
/// Crossing requires two full turns, strict radial
/// intersection and a common interval inside both walls at every azimuth.
///
/// For certified planes, cylinders, cones, spheres and tori, disjoint
/// projections of the complete parameter domains can establish separation.
/// For a spline, project every control in the original net, including
/// interior controls. A spline and a cylinder or cone can also share
/// a level circular rim when the net confines every possible contact
/// to the rim in both height and azimuth. A complete chain of one or more
/// edges on a spline side can bound contact when other controls project strictly
/// beyond the neighboring chart. On a strip, the transverse cuts bound
/// travel back to the retained part of that side. A single piece of a
/// multi-edge side cannot stand in for its neighbors.
/// A plane can meet a sphere or torus along a parallel spanning the
/// chart in longitude. Check the meridian chords or bound the entire
/// circular cap at a tangency. A plane can also share a torus meridian
/// when the opposite branch is excluded. For a cylinder, bound the
/// radius in the round chart over the full height or confine contact
/// to one meridian using both bounded projections.
/// Otherwise, the spline nets and lifted outlines of ruled patches
/// can also separate unrelated faces or confine all
/// contact within the model gap of one shared vertex or straight edge.
/// Repeated calls in either order reuse results for outline searches
/// and spline, sphere or torus chart checks, including inconclusive results.
/// The first such pairs up to the body's edge count are stored.
/// Hits consume the same budget as fresh checks.
/// The caller can use [`crate::bounds::FaceIndex`] for candidate generation.
/// These checks give model-gap evidence, not exact polygon predicates or
/// a solid validity certificate.
#[derive(Debug)]
pub struct SectionContacts<'a, F = (), E = ()> {
    body: &'a Body<F, E>,
    regions: Vec<Region>,
    trims: Vec<Option<&'a LoopTrims>>,
    sweep: Sweep,
    outline: outline::OutlineQuery,
    traces: Vec<trace::Trace>,
    refinement: Option<Box<refine::Search<'a>>>,
    retained: BTreeMap<[FaceId; 2], (SectionContact, u16)>,
    policy: BoundaryValidationPolicy,
    remaining: usize,
}

impl<'a, F, E> SectionContacts<'a, F, E> {
    /// Validate local arrangements and prepare the supported trim regions once.
    /// The query budget is independent of local validation work.
    ///
    /// # Errors
    /// Returns the local validation error if the boundary cannot be admitted.
    /// A face lacking a trim proof stays unresolved.
    pub fn prepare(
        body: &'a Body<F, E>,
        policy: &BoundaryValidationPolicy,
        max_tests: usize,
    ) -> Result<Self, BoundaryValidationError> {
        Self::prepare_inner(body, policy, max_tests, false)
    }

    /// Like [`Self::prepare`], with bounded subdivision for inconclusive pairs.
    ///
    /// Enclose both surface interiors on progressively smaller parameter
    /// rectangles. For unrelated faces every candidate must clear five
    /// model gaps. For incident faces every possible intersection must lie
    /// within the model gap of a shared vertex or a shared edge. For a
    /// straight edge each corner of the overlap may use a different
    /// point on the finite segment. For a curved edge one enclosed
    /// source point must cover the whole overlap of each cell pair.
    /// This can prove separation or confine contact, never establish a crossing.
    /// Missing trim proofs, unsupported features and exhausted subdivision
    /// limits leave the pair [`SectionContact::Unresolved`].
    ///
    /// Retains linear spline trim segments and reuses scratch across pairs.
    /// In addition to [`Self::classify`] charges, reserve 1,024 tests per
    /// subdivision search, or 8,192 tests and 513 edge sites for a shared edge.
    /// Cache hits cost the same. Use [`Self::prepare`] for lower latency.
    ///
    /// # Errors
    /// Returns the same admission errors as [`Self::prepare`].
    pub fn prepare_refined(
        body: &'a Body<F, E>,
        policy: &BoundaryValidationPolicy,
        max_tests: usize,
    ) -> Result<Self, BoundaryValidationError> {
        Self::prepare_inner(body, policy, max_tests, true)
    }

    fn prepare_inner(
        body: &'a Body<F, E>,
        policy: &BoundaryValidationPolicy,
        max_tests: usize,
        refined: bool,
    ) -> Result<Self, BoundaryValidationError> {
        let mut refinement = refined.then(Box::<refine::Search<'_>>::default);
        let mut regions = Vec::new();
        let boundary = body.indexed_boundary_with_sides(
            policy,
            &mut crate::geometry::SourceBudget::with_work(policy.max_source_work),
            |id, patch| {
                let face = &body.faces()[id.index()];
                let Surface::Spline(net) = &face.surface else {
                    unreachable!()
                };
                if let Some(search) = &mut refinement {
                    search.retain(id, net, patch);
                }
                let boundary = match patch {
                    super::spline::Patch::Natural(b) => Some(b),
                    _ => None,
                };
                let sides = core::array::from_fn(|i| {
                    boundary.and_then(|b| Rail::prepare(b, net, i, policy.max_gap))
                });
                regions.resize_with(body.faces().len(), || Region::Other);
                regions[id.index()] = Region::Spline {
                    edges: face
                        .loops
                        .iter()
                        .map(|l| body.loops()[l.index()].coedges.len())
                        .sum(),
                    controls: net.points().len(),
                    sides,
                };
            },
        )?;
        regions.resize_with(body.faces().len(), || Region::Other);
        for (i, (f, region)) in body.faces().iter().zip(&mut regions).enumerate() {
            if !matches!(boundary.report.face_trims[i], TrimValidation::Certified(_)) {
                *region = Region::Other;
                continue;
            }
            let id = FaceId(crate::usize_to_u32(i));
            let circular = || {
                let uses = || {
                    f.loops
                        .iter()
                        .flat_map(|l| body.loops()[l.index()].coedges.iter())
                };
                let spline_controls = uses()
                    .filter_map(|co| match body.edges()[co.edge.index()].regular()? {
                        (crate::geometry::Curve::Nurbs(n), _) => Some(n.curve().points().len()),
                        _ => None,
                    })
                    .fold(0_usize, usize::saturating_add);
                CircularRegion {
                    band: Wall::prepare(body, id, &boundary.trims, policy.max_gap).map(Box::new),
                    edge_count: uses().count(),
                    spline_controls,
                }
            };
            *region = match &f.surface {
                Surface::Plane(_) => {
                    Region::Plane(PlanarRegion::prepare(body, id, &boundary.trims))
                }
                Surface::Cylinder(_) => Region::Cylinder(circular()),
                Surface::Cone(_) => Region::Cone(circular()),
                Surface::Sphere(_) | Surface::Torus(_) => Region::ChartOnly,
                Surface::Spline(_) => continue,
                _ => Region::Other,
            };
        }
        let traces = trace::prepare(body, &regions, &boundary.trims, policy.max_gap);
        Ok(Self {
            traces,
            refinement,
            retained: BTreeMap::new(),
            body,
            regions,
            trims: boundary.trims,
            sweep: Sweep::default(),
            outline: outline::OutlineQuery::default(),
            policy: *policy,
            remaining: max_tests,
        })
    }

    /// Unspent work units.
    #[must_use]
    pub fn remaining(&self) -> usize {
        self.remaining
    }

    /// Check two distinct faces in either order. Charge one unit per pair.
    /// For two certified faces, add one per spline surface control.
    /// Unless either face is a sphere or torus, also charge for both outlines:
    /// one per boundary use (the first four on each cylinder or cone are
    /// included), plus one per spline curve control on planes, cylinders
    /// and cones, including sources of projected rims.
    /// The outline test can search up to 32 directions within the
    /// pair charge. An inconclusive search cannot establish contact.
    ///
    /// For two planes, the face outlines can bound all possible contact
    /// within the model gap of one shared edge even if the event order
    /// is uncertain and [`Self::planar_section`] returns `Ok(None)`.
    ///
    /// # Errors
    /// Invalid IDs and insufficient work are refused before each stage.
    /// If only the refinement budget is insufficient, the initial pair
    /// charge still applies.
    pub fn classify(&mut self, pair: [FaceId; 2]) -> Result<SectionContact, SectionContactError> {
        use SectionContactError as Error;
        let [a, b] = pair;
        if a == b || pair.iter().any(|i| i.index() >= self.regions.len()) {
            return Err(Error::InvalidPair(pair));
        }
        // Use the same projection and arithmetic for either input order.
        let [a, b] = if a.index() < b.index() { pair } else { [b, a] };
        let first = &self.regions[a.index()];
        let second = &self.regions[b.index()];
        let cost = match (first, second) {
            (Region::Other, _) | (_, Region::Other) => 1,
            (Region::ChartOnly, Region::Spline { controls, .. })
            | (Region::Spline { controls, .. }, Region::ChartOnly) => controls.saturating_add(1),
            (Region::ChartOnly, _) | (_, Region::ChartOnly) => 1,
            _ => first
                .boundary_work()
                .saturating_add(second.boundary_work())
                .saturating_add(1),
        };
        self.remaining = self.remaining.checked_sub(cost).ok_or(Error::WorkLimit)?;
        let i = self.traces.partition_point(|t| t.pair < [a, b]);
        if let Some(t) = self.traces.get(i)
            && t.pair == [a, b]
        {
            if self
                .traces
                .get(i + 1)
                .is_some_and(|next| next.pair == t.pair)
            {
                return Ok(SectionContact::Unresolved);
            }
            return Ok(t.contact);
        }
        if let Some(&(contact, extra)) = self.retained.get(&[a, b]) {
            self.remaining = self
                .remaining
                .checked_sub(usize::from(extra))
                .ok_or(Error::WorkLimit)?;
            return Ok(contact);
        }
        let face = |id: FaceId| &self.body.faces()[id.index()];
        let surface = |id| &face(id).surface;
        let cylinder = |id| match surface(id) {
            Surface::Cylinder(c) => c,
            _ => unreachable!(),
        };
        let mut plane_wall = |p, region: &PlanarRegion, c, wall: Option<&Wall>| {
            let cylinder = cylinder(c);
            let has_edge = |edge| {
                face(p).loops.iter().any(|l| {
                    self.body.loops()[l.index()]
                        .coedges
                        .iter()
                        .any(|co| co.edge == edge)
                })
            };
            wall.and_then(|band| {
                let cut = cylinder::Cut::new(surface(p), cylinder, band, &self.policy)?;
                if let Some(outcome) = cut.whole(has_edge) {
                    return Some(outcome);
                }
                let section = cut.clip(self.body, p, region, 0, &mut self.sweep)?;
                Some(if section.spans.is_empty() {
                    SectionContact::Separated
                } else {
                    SectionContact::Crossing
                })
            })
            .or_else(|| {
                let (point, radius) = region.disk(face(p))?;
                misses_disk(cylinder, face(c).domain, point, radius, self.policy.max_gap)
            })
        };
        let smaller_first = if first.edge_count() <= second.edge_count() {
            [a, b]
        } else {
            [b, a]
        };
        let contact = match (first, second) {
            (Region::Plane(_), Region::Plane(_)) => {
                if let Some(section) = clip(
                    self.body,
                    &self.trims,
                    &mut self.sweep,
                    [a, b],
                    self.policy.max_gap,
                ) {
                    return Ok(planar::contact(&section));
                }
                None
            }
            (Region::Plane(p), Region::Cone(wall)) | (Region::Cone(wall), Region::Plane(p)) => {
                let slot = usize::from(matches!(first, Region::Cone(_)));
                wall.band
                    .as_deref()
                    .and_then(|band| {
                        cone::clip(
                            self.body,
                            [a, b],
                            turn::Input {
                                slot,
                                plane: p,
                                band,
                            },
                            &self.policy,
                            &mut self.sweep,
                        )
                    })
                    .map(|section| {
                        if section.spans.is_empty() {
                            SectionContact::Separated
                        } else {
                            SectionContact::Crossing
                        }
                    })
            }
            (Region::Plane(p), Region::Cylinder(y)) => plane_wall(a, p, b, y.band.as_deref()),
            (Region::Cylinder(x), Region::Plane(p)) => plane_wall(b, p, a, x.band.as_deref()),
            (Region::Cylinder(x), Region::Cylinder(y)) => parallel(
                [a, b].map(cylinder),
                [a, b].map(|id| face(id).domain),
                [x.band.as_deref(), y.band.as_deref()],
                self.policy.max_gap,
            ),
            (Region::Other, _) | (_, Region::Other) => return Ok(SectionContact::Unresolved),
            _ => None,
        }
        .or_else(|| {
            crate::geometry::separated_charts(
                [a, b].map(|id| (surface(id), face(id).domain)),
                self.policy.max_gap,
            )
            .then_some(SectionContact::Separated)
        });
        // A surface with a curved meridian need not lie in the
        // convex hull of its outline. Only use complete chart bounds.
        let chart_only = |region: &Region| matches!(region, Region::ChartOnly);
        let spline = |region: &Region| matches!(region, Region::Spline { .. });
        if chart_only(first)
            || chart_only(second)
            || (contact.is_some() && (spline(first) || spline(second)))
        {
            return self.remember([a, b], contact);
        }
        let contact = contact.or_else(|| {
            let (p, w) = match (first, second) {
                (Region::Plane(_), Region::Cone(_) | Region::Cylinder(_)) => (a, b),
                (Region::Cone(_) | Region::Cylinder(_), Region::Plane(_)) => (b, a),
                _ => return None,
            };
            let Surface::Plane(plane) = surface(p) else {
                return None;
            };
            let projection = crate::geometry::PlaneProjection::beyond_wall(
                plane,
                face(p).domain,
                surface(w),
                face(w).domain,
                self.policy.max_gap,
            )?;
            (outline::minimum(self.body, p, &self.trims, &projection)? > 0.)
                .then_some(SectionContact::Separated)
        });
        if let Some(c) = contact {
            return Ok(c);
        }
        let contact = self.outline.classify(
            self.body,
            smaller_first,
            &self.trims,
            &self.regions,
            self.policy.max_gap,
        );
        self.remember([a, b], contact)
    }

    fn remember(
        &mut self,
        pair: [FaceId; 2],
        contact: Option<SectionContact>,
    ) -> Result<SectionContact, SectionContactError> {
        let (contact, extra) = if contact.is_none()
            && let Some(search) = &mut self.refinement
        {
            search.classify(
                self.body,
                pair,
                &self.trims,
                self.policy.max_gap,
                self.remaining,
            )?
        } else {
            (contact, 0)
        };
        self.remaining -= usize::from(extra);
        let result = contact.unwrap_or(SectionContact::Unresolved);
        // Bound storage even at vertices with quadratically many pairs.
        if self.retained.len() < self.body.edges().len() {
            self.retained.insert(pair, (result, extra));
        }
        Ok(result)
    }
}

// Outward range of a difference over the full period. Subtract the
// coefficients before bounding, so common oblique slopes cancel.
fn difference(a: AxialHarmonic, b: AxialHarmonic) -> [f64; 2] {
    let [z, x, y] = a.coefficients();
    let [z0, x0, y0] = b.coefficients();
    let r = ((x - x0).abs().next_up() + (y - y0).abs().next_up()).next_up();
    [
        ((z - z0).next_down() - r).next_down(),
        ((z - z0).next_up() + r).next_up(),
    ]
}

// Project both rim envelopes onto one physical axis. The outer interval
// contains the whole band. The inner interval belongs to every ruling and
// can be empty. Negative scale swaps the two rims for a reversed axis.
fn heights(band: &Wall, origin: f64, scale: f64) -> Option<[[f64; 2]; 2]> {
    let mut limits = band
        .boundaries
        .map(|rim| rim.bounds().map(|t| origin + scale * t));
    if !limits.iter().flatten().all(|t| t.is_finite()) {
        return None;
    }
    if scale < 0. {
        limits.reverse();
        for rim in &mut limits {
            rim.reverse();
        }
    }
    let [[min_lower, max_lower], [min_upper, max_upper]] = limits;
    Some([[min_lower, max_upper], [max_lower, min_upper]])
}

// On a circular arc the nearest and farthest points to a projected axis
// are endpoints or lie on the line of centers. The chord normal points
// at the mid-angle. Its half-space includes the entire arc, including
// major arcs, without having to unwrap the direction of either extremum.
fn arc_distances(
    arc: &Cylinder,
    u: ParameterRange,
    delta: [f64; 3],
    distance: f64,
    margin: f64,
) -> [f64; 2] {
    use exedra_math::dot;
    let full = [(distance - arc.radius()).abs(), distance + arc.radius()];
    let [lo, hi] = u.bounds();
    if lo < -32. || hi > 32. || u.span() >= core::f64::consts::TAU {
        return full;
    }
    let [x, y] = [0, 1].map(|i| dot(delta, arc.frame().rows.map(|r| r[i])));
    let (s, c) = libm::sincos(lo.midpoint(hi));
    let projection = x * c + y * s;
    // Exclude an extremum only when its direction is strictly outside
    // the chord. Uncertain signs retain the full-orbit bound.
    let limit = distance * libm::cos(0.5 * u.span()) - margin;
    let near_outside = projection < limit;
    let far_outside = -projection < limit;
    if !near_outside && !far_outside {
        return full;
    }
    let [a, b] = [lo, hi].map(|t| {
        let (s, c) = libm::sincos(t);
        libm::hypot(x - arc.radius() * c, y - arc.radius() * s)
    });
    if !(a.is_finite() && b.is_finite()) {
        return full;
    }
    [
        if near_outside { a.min(b) } else { full[0] },
        if far_outside { a.max(b) } else { full[1] },
    ]
}

// Distance to the projected center ignores height, so it bounds every
// point on the wall even for an oblique plane or a nonrectangular trim.
fn misses_disk(
    cylinder: &Cylinder,
    domain: ParameterDomain,
    point: [f64; 3],
    radius: f64,
    gap: f64,
) -> Option<SectionContact> {
    use exedra_math::{cross, normalize, sub};
    let frame = cylinder.frame().rows;
    let axis = normalize(frame.map(|r| r[2]))?;
    let origin = frame.map(|r| r[3]);
    let perpendicular = cross(sub(point, origin), axis);
    let [x, y, z] = perpendicular;
    let distance = libm::hypot(libm::hypot(x, y), z);
    let scale = point
        .into_iter()
        .chain(origin)
        .chain(domain.v.bounds())
        .map(f64::abs)
        .fold(f64::MIN_POSITIVE, f64::max);
    let margin = 3. * gap
        + 8. * FRAME_TOLERANCE * (distance + radius + cylinder.radius())
        + 512. * f64::EPSILON * scale;
    if !margin.is_finite() {
        return None;
    }
    let offset = cross(axis, perpendicular);
    let [near, _] = arc_distances(cylinder, domain.u, offset, distance, margin);
    (near > radius + margin).then_some(SectionContact::Separated)
}

fn parallel(
    [a, b]: [&Cylinder; 2],
    domains: [ParameterDomain; 2],
    walls: [Option<&Wall>; 2],
    gap: f64,
) -> Option<SectionContact> {
    use exedra_math::{
        cross, dot, normalize,
        predicates::{Orientation, orient2d},
        sub,
    };
    let column = |c: &Cylinder, k: usize| c.frame().rows.map(|r| r[k]);
    let za = column(a, 2);
    let zb = column(b, 2);
    // Identical and reversed axes are common in extrusions. Otherwise
    // require all three cross-product components to vanish exactly.
    // A small angle can produce a large offset over a long wall.
    if za != zb && za != zb.map(|x| -x) {
        for (i, j) in [(0, 1), (1, 2), (2, 0)] {
            if orient2d([0.; 2], [za[i], za[j]], [zb[i], zb[j]]) != Orientation::Collinear {
                return None;
            }
        }
    }
    let axis = normalize(za)?;
    let delta = sub(column(b, 3), column(a, 3));
    let [dx, dy, dz] = cross(delta, axis);
    let distance = libm::hypot(libm::hypot(dx, dy), dz);
    let sum = a.radius() + b.radius();
    let difference = (a.radius() - b.radius()).abs();
    // A near-rigid basis bounds both radial distortion and the axial
    // projection of its radial vectors. For any unit (cos,sin), the
    // squared length error and axial leakage are each at most 2 frame
    // tolerances before rounding. Include translation and projection error.
    let magnitude = column(a, 3)
        .into_iter()
        .chain(column(b, 3))
        .chain(domains.into_iter().flat_map(|domain| domain.v.bounds()))
        .map(f64::abs)
        .fold(sum.max(f64::MIN_POSITIVE), f64::max);
    // A general trim has only the local validation allowance. Include
    // frame distortion of the projected center as well as both radii.
    let error = walls.map(|w| w.map_or(gap, |w| w.max_gap));
    let margin = gap
        + 2. * error[0].max(error[1])
        + 8. * FRAME_TOLERANCE * (sum + distance)
        + 512. * f64::EPSILON * magnitude;
    if !distance.is_finite() || !margin.is_finite() {
        return None;
    }
    if distance > sum + margin || distance + margin < difference {
        return Some(SectionContact::Separated);
    }
    // Remove axial displacement before using either radial frame.
    // Even tiny deviations from orthogonality can amplify a long offset.
    let offset = cross(axis, [dx, dy, dz]);
    let outside = |[near, far]: [f64; 2], radius| near > radius + margin || far + margin < radius;
    if outside(
        arc_distances(a, domains[0].u, offset, distance, margin),
        b.radius(),
    ) || outside(
        arc_distances(b, domains[1].u, offset.map(|x| -x), distance, margin),
        a.radius(),
    ) {
        return Some(SectionContact::Separated);
    }
    let [Some(x), Some(y)] = walls else {
        return None;
    };
    let [outer_a, inner_a] = heights(x, 0., dot(axis, za))?;
    let [outer_b, inner_b] = heights(y, dot(axis, delta), dot(axis, zb))?;
    if outer_a[1] + margin < outer_b[0] || outer_b[1] + margin < outer_a[0] {
        return Some(SectionContact::Separated);
    }
    // Strictly intersecting transverse profiles have common generators.
    // A common inner interval guarantees they survive both sets of trims.
    (x.sides.is_none()
        && y.sides.is_none()
        && distance > difference + margin
        && distance + margin < sum
        && inner_a[0].max(inner_b[0]) + margin < inner_a[1].min(inner_b[1]))
    .then_some(SectionContact::Crossing)
}
