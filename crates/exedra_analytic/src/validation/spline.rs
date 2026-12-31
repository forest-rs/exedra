// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Rectangles and transverse cuts on clamped tensor-product splines.

use super::BoundaryValidationPolicy;
use crate::{
    body::{BoundaryLoop, Coedge, Edge, EdgeId, Sense, VertexId},
    geometry::{Curve, NurbsSurface, SourceBudget},
};
use alloc::vec::Vec;
use exedra_curves::enclosure::{EnclosureError, PointEnclosure};
mod gap;
use gap::Work;
mod split;
mod strip;
#[cfg(test)]
mod tests;
mod trace;

type Point = [f64; 3];

/// One portion of a split side, in face traversal order.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SplineSpan {
    /// Original oriented edge use.
    pub coedge: Coedge,
    /// Start and end along the varying knot axis in face traversal order.
    /// These decrease when the face traverses the side backwards.
    pub parameters: [f64; 2],
}

/// One knot of a piecewise linear correspondence in the surface chart.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SplineSample {
    /// Fraction along the oriented edge use, from zero to one.
    pub fraction: f64,
    /// Native surface knot coordinates.
    pub uv: [f64; 2],
}

/// A directed source edge and its certified parameter-space path.
#[derive(Clone, Debug, PartialEq)]
pub struct SplineTrace {
    /// Original oriented edge use.
    pub coedge: Coedge,
    /// Strictly ordered in fraction and monotone across the strip.
    /// Interpolate UV linearly in the fraction between successive samples.
    pub samples: alloc::boxed::Box<[SplineSample]>,
}

/// One side of a spline rectangle or a strip cut from it.
#[derive(Clone, Debug, PartialEq)]
pub enum SplineSide {
    /// An input edge in face traversal order.
    Edge(Coedge),
    /// Consecutive uses on a natural side. A trimmed rail may have only one.
    Split(alloc::boxed::Box<[SplineSpan]>),
    /// A transverse graph joining opposite rails, in face traversal order.
    Graph(alloc::boxed::Box<[SplineTrace]>),
    /// One of two coincident opposite sides joining closed rims.
    Seam,
    /// An implicit side whose entire control hull lies within the gap
    /// allowance of its first control.
    Pole,
}

/// Correspondence of the four sides of a spline patch.
#[derive(Clone, Debug, PartialEq)]
pub struct SplineBoundary {
    /// Sides at V minimum, U maximum, V maximum and U minimum, in that
    /// order regardless of face sense or the source loop's starting edge.
    /// A graph replaces the corresponding side toward the interior.
    pub sides: [SplineSide; 4],
    /// Largest accepted endpoint, side, implicit seam or pole gap bound.
    pub max_gap: f64,
}

/// Why a spline face could not be matched to a rectangle or strip.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum SplineBoundaryError {
    /// Invalid tolerance, unclamped net or a possible interior jump.
    Input,
    /// Expected a connected loop of at least three edges, or one or two single-edge rims.
    Layout,
    /// Invalid edge reference, vertex incidence or edge geometry.
    Edge(EdgeId),
    /// Endpoint locations or orientation do not identify a unique side.
    Corners(EdgeId),
    /// Whole-side agreement with the bounded edge was not established.
    Correspondence(EdgeId),
    /// Opposite sides do not match, or a missing rim is not a pole.
    Closure,
    /// The policy's occurrence or spline work limit was exceeded.
    Limit,
    /// Outward arithmetic or scratch capacity could not support the check.
    Numeric,
}
use SplineBoundaryError as Error;
impl core::fmt::Display for Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "spline boundary: {self:?}")
    }
}
impl core::error::Error for Error {}
impl From<EnclosureError> for Error {
    fn from(error: EnclosureError) -> Self {
        match error {
            EnclosureError::WorkLimit => Self::Limit,
            _ => Self::Numeric,
        }
    }
}

fn distance(a: Point, b: Point) -> Result<f64, Error> {
    if a == b && a.iter().all(|v| v.is_finite()) {
        return Ok(0.);
    }
    Ok(PointEnclosure::point(a)?.distance_bounds(b)?[1])
}

fn ends(curve: &Curve) -> [Point; 2] {
    let Curve::Nurbs(n) = curve else {
        unreachable!()
    };
    let p = n.curve().points();
    [p[0], p[p.len() - 1]]
}

// Clamping makes the four outer controls the exact corners. Use
// them to check the full loop before allocating any section curves.
fn side_endpoints(s: &NurbsSurface) -> Result<[[Point; 2]; 4], Error> {
    for (knots, [a, b]) in s.knots().into_iter().zip(s.domain()) {
        if knots[0] != a || knots.last() != Some(&b) {
            return Err(Error::Input);
        }
    }
    let p = s.points();
    let stride = s.dimensions()[1];
    let [a, b, c, d] = [p[0], p[p.len() - stride], p[p.len() - 1], p[stride - 1]];
    Ok([[a, b], [b, c], [d, c], [a, d]])
}

fn sections(s: &NurbsSurface) -> Result<[Curve; 4], Error> {
    let [u, v] = s.domain();
    let section = |c: Option<_>| Curve::nurbs(c.ok_or(Error::Input)?).map_err(|_| Error::Input);
    Ok([
        section(s.iso_v(v[0]))?,
        section(s.iso_u(u[1]))?,
        section(s.iso_v(v[1]))?,
        section(s.iso_u(u[0]))?,
    ])
}

// Equal ends alone can also describe a closed curve. The section is
// clamped, so constant controls prove collapse over the whole side.
fn constant_side(curve: &Curve) -> bool {
    let Curve::Nurbs(n) = curve else {
        unreachable!()
    };
    let p = n.curve().points();
    p.iter().all(|q| *q == p[0])
}

fn inverted(side: usize, sense: Sense) -> bool {
    (side >= 2) != (sense == Sense::Reverse)
}

// Positive face traversal increases U along V min, then V along U max,
// and decreases the respective parameters on the opposite two sides.
fn match_side(
    endpoints: &[[Point; 2]; 4],
    co: Coedge,
    sense: Sense,
    points: [Point; 2],
    tol: f64,
) -> Result<(usize, f64), Error> {
    let mut found = None;
    for (k, mut pair) in endpoints.iter().copied().enumerate() {
        let reverse = co.reversed != inverted(k, sense);
        if reverse {
            pair.swap(0, 1);
        }
        let gap = distance(pair[0], points[0])?.max(distance(pair[1], points[1])?);
        if gap <= tol && found.replace((k, gap)).is_some() {
            return Err(Error::Corners(co.edge));
        }
    }
    found.ok_or(Error::Corners(co.edge))
}

// Both layout checks establish edge and vertex incidence before this call.
fn whole_side<E>(
    curve: &Curve,
    backwards: bool,
    co: Coedge,
    edges: &[Edge<E>],
    vertices: &[Point],
    tol: f64,
    work: &mut Work<'_>,
) -> Result<f64, Error> {
    let edge = &edges[co.edge.index()];
    let points = [vertices[edge.start.index()], vertices[edge.end.index()]];
    let (source, range) = edge.regular().ok_or(Error::Edge(co.edge))?;
    gap::edge(
        curve,
        backwards != co.reversed,
        source,
        range,
        points,
        tol,
        work,
    )?
    .filter(|g| *g <= tol)
    .ok_or(Error::Correspondence(co.edge))
}

/// Match an oriented rectangle or strip to a
/// clamped, continuous spline surface. Coordinates and `policy.max_gap`
/// must have the same units. No input geometry is moved or healed.
///
/// Supply a loop of edges in face order. On a rectangle each
/// corner must match a unique loop vertex. Consecutive edges
/// may divide a side at interior knots or within spans. The search for
/// split parameters is approximate. Acceptance requires ordered cuts,
/// vertex agreement and whole-interval bounds on every piece. A three-edge
/// loop is also accepted if every control on the missing side coincides
/// exactly at a pole. Its two neighbors must share the same vertex ID.
/// A four-use loop can alternate two distinct closed rims with opposite
/// uses of one seam. Both copies must match the seam and each other.
/// Otherwise the edges in the loop must be distinct.
/// Alternatively, supply one or two single-edge loops on closed rims.
/// These require matching seam curves. A missing second rim must collapse
/// to a pole within the gap allowance. Edge directions
/// follow the face sense relative to U cross V. Spline edges are compared
/// by increasing piecewise linear correspondence, lines by affine
/// traversal and circular or elliptical arcs by monotone angle. Conic
/// intervals are limited to one turn with both endpoints within two turns
/// of zero. A full turn requires exact endpoint closure and a proof of one
/// revolution. Gaps are checked along the entire sides.
///
/// A strip follows opposite natural sides (rails) and crosses between
/// them along lines, splines or conic arcs. Conics use an auxiliary chord
/// chain with its own error bound, charged against the same tolerance. All edge junctions must be on the
/// natural boundary. Transverse cuts advance strictly across the chart
/// and occupy disjoint ranges along the rails. A cut may follow part
/// of a natural side. A rail whose controls all coincide can be omitted
/// at a pole. The two incident cuts then use separate chart corners for
/// the shared vertex. Each linear UV piece is checked against its source
/// interval over the original rational surface. Projection only proposes
/// the correspondence and may miss a valid cut.
///
/// This checks a proposed boundary only. It does not establish regularity
/// or injectivity inside the rectangle, or certify a shell. General
/// interior loops and holes are unsupported.
///
/// # Errors
/// Returns a structured refusal for invalid topology, ambiguous corners,
/// unsupported curves, inconclusive correspondence or budget exhaustion.
/// The larger of four and the input count must fit `max_coedges`.
/// Corner comparisons for split sides, combined curve controls and proof
/// work (including the split search) each have a `max_pair_tests` limit.
pub fn validate_spline_boundary<E>(
    surface: &NurbsSurface,
    sense: Sense,
    vertices: &[Point],
    edges: &[Edge<E>],
    loops: &[BoundaryLoop],
    policy: &BoundaryValidationPolicy,
) -> Result<SplineBoundary, Error> {
    let limits = policy.max_pair_tests;
    let mut budget = SourceBudget::new(limits, limits as u64);
    let rings: &[&BoundaryLoop] = match loops {
        [a] => &[a],
        [a, b] => &[a, b],
        _ => return Err(Error::Layout),
    };
    check(
        surface,
        sense,
        vertices,
        edges,
        rings,
        policy,
        &mut Work::new(&mut budget),
    )
}

fn check<E>(
    surface: &NurbsSurface,
    sense: Sense,
    vertices: &[Point],
    edges: &[Edge<E>],
    loops: &[&BoundaryLoop],
    policy: &BoundaryValidationPolicy,
    work: &mut Work<'_>,
) -> Result<SplineBoundary, Error> {
    use SplineSide::{Edge as Use, Pole, Seam};
    let tol = policy.max_gap;
    if !tol.is_finite() || tol < 0. {
        return Err(Error::Input);
    }
    let limit = policy.max_pair_tests;
    let [nu, nv] = surface.dimensions();
    if policy.max_coedges < 4 || nu.saturating_add(nv) > limit / 2 {
        return Err(Error::Limit);
    }
    if let [boundary] = loops
        && boundary.coedges.len() > 4
    {
        return split::validate(
            surface,
            sense,
            vertices,
            edges,
            &boundary.coedges,
            policy,
            work,
        );
    }
    let rims = match loops {
        [l] if matches!(l.coedges.len(), 3 | 4) => false,
        [_] | [_, _] if loops.iter().all(|l| l.coedges.len() == 1) => true,
        _ => return Err(Error::Layout),
    };
    // A four-edge strip can name its seam twice. Only opposite,
    // oppositely directed uses of a single open edge qualify. The other
    // two edges must be distinct closed rims on different vertices.
    let seam = match loops {
        [l] if l.coedges.len() == 4 => (0..2).find_map(|i| {
            let [a, b, c, d] = core::array::from_fn(|j| l.coedges[(i + j) % 4]);
            (a.edge == c.edge
                && a.reversed != c.reversed
                && b.edge != d.edge
                && b.edge != a.edge
                && d.edge != a.edge)
                .then_some(a.edge)
        }),
        _ => None,
    };
    let endpoints = side_endpoints(surface)?;
    let mut sides = [const { Seam }; 4];
    let mut corners = [None; 4];
    let mut max_gap = 0_f64;
    for boundary in loops {
        let chain = &boundary.coedges;
        let mut first = None;
        let mut previous = 0;
        for (i, &co) in chain.iter().enumerate() {
            let id = co.edge;
            let edge = edges.get(id.index()).ok_or(Error::Edge(id))?;
            let next = chain[(i + 1) % chain.len()];
            let other = edges.get(next.edge.index()).ok_or(Error::Edge(next.edge))?;
            let end = if co.reversed { edge.start } else { edge.end };
            let start = if next.reversed {
                other.end
            } else {
                other.start
            };
            if end != start
                || (seam.is_none() && corners.contains(&Some(end)))
                || (edge.start == edge.end) != (rims || seam.is_some_and(|s| s != id))
                || (seam != Some(id) && sides.iter().any(|s| matches!(s, Use(c) if c.edge == id)))
            {
                return Err(Error::Edge(id));
            }
            let point = |v: VertexId| vertices.get(v.index()).copied().ok_or(Error::Edge(id));
            let points = [point(edge.start)?, point(edge.end)?];
            let (k, corner) = match match_side(&endpoints, co, sense, points, tol) {
                Err(Error::Corners(_))
                    if chain.len() == 4
                        || (chain.len() == 3 && endpoints.iter().any(|[a, b]| a == b)) =>
                {
                    return split::validate(surface, sense, vertices, edges, chain, policy, work);
                }
                result => result?,
            };
            let offset = *first.get_or_insert(k);
            let step = if sense == Sense::Forward { 1 } else { 3 };
            // Strict cyclic order allows one omitted pole in a triangle.
            let position = (k + 4 - offset) * step % 4;
            if sides[k] != Seam || (i > 0 && position <= previous) {
                return Err(Error::Corners(id));
            }
            previous = position;
            max_gap = max_gap.max(corner);
            sides[k] = Use(co);
            corners[k] = Some(end);
        }
    }
    let curves = sections(surface)?;
    if !rims && let Some(k) = sides.iter().position(|s| *s == Seam) {
        if !constant_side(&curves[k]) {
            return Err(Error::Closure);
        }
        sides[k] = Pole;
    }
    for (k, side) in sides.iter().enumerate() {
        let Use(co) = *side else { continue };
        let gap = whole_side(
            &curves[k],
            inverted(k, sense),
            co,
            edges,
            vertices,
            tol,
            work,
        )?;
        max_gap = max_gap.max(gap);
    }
    let seam_side = if rims {
        // The high bit selects the opposite side. The low bit
        // switches between the rim and seam directions.
        let k = sides
            .iter()
            .position(|s| matches!(s, Use(_)))
            .ok_or(Error::Layout)?;
        let opposite = k ^ 2;
        if loops.len() == 1 {
            let Curve::Nurbs(pole) = &curves[opposite] else {
                unreachable!()
            };
            let p = pole.curve().points();
            for &q in p {
                let gap = distance(p[0], q)?;
                if gap > tol {
                    return Err(Error::Closure);
                }
                max_gap = max_gap.max(gap);
            }
            sides[opposite] = Pole;
        } else if sides[opposite] == Seam {
            return Err(Error::Closure);
        }
        Some(k ^ 1)
    } else if let Some(id) = seam {
        let k = sides
            .iter()
            .position(|s| matches!(s, Use(c) if c.edge == id))
            .ok_or(Error::Layout)?;
        Some(k)
    } else {
        None
    };
    if let Some(a) = seam_side {
        let gap = gap::seam(&curves[a], &curves[a ^ 2], tol, work)?;
        if gap > tol {
            return Err(Error::Closure);
        }
        max_gap = max_gap.max(gap);
    }
    Ok(SplineBoundary { sides, max_gap })
}

pub(crate) enum Patch {
    Natural(SplineBoundary),
    Trimmed {
        rings: Vec<Vec<SplineTrace>>,
        clearance: f64,
    },
}

/// Body admission also requires local regularity and exact pole collapse.
/// The shared budget spans all faces, including ruled sources.
pub(crate) fn admit<F, E>(
    body: &super::Body<F, E>,
    id: super::FaceId,
    net: &NurbsSurface,
    max_gap: f64,
    budget: &mut SourceBudget,
) -> Result<(usize, f64, Patch), super::BodyError> {
    use super::BodyError;
    use exedra_curves::enclosure::{EnclosureScratch, SurfaceRegularity};
    let face = &body.faces()[id.index()];
    let fail = |error| BodyError::SplineBoundary { face: id, error };
    if [face.domain.u.bounds(), face.domain.v.bounds()] != net.domain() {
        return Err(fail(Error::Input));
    }
    let ring = |loop_id| {
        body.boundary_loop(loop_id)
            .ok_or(BodyError::MissingLoop { face: id, loop_id })
    };
    let many;
    let loops: &[&BoundaryLoop] = match *face.loops.as_slice() {
        [a] => &[ring(a)?],
        [a, b] => &[ring(a)?, ring(b)?],
        [] => return Err(fail(Error::Layout)),
        _ => {
            if !budget.enclosures(face.loops.len() as u64) {
                return Err(fail(Error::Limit));
            }
            many = face
                .loops
                .iter()
                .copied()
                .map(ring)
                .collect::<Result<Vec<_>, _>>()?;
            &many
        }
    };
    budget
        .admit_controls(net.points().len())
        .ok_or_else(|| fail(Error::Limit))?;
    let policy = BoundaryValidationPolicy {
        max_gap,
        ..Default::default()
    };
    let mut work = Work::new(budget);
    let (gap, matched) = match check(
        net,
        face.sense,
        body.vertices(),
        body.edges(),
        loops,
        &policy,
        &mut work,
    ) {
        Ok(boundary) => (boundary.max_gap, Patch::Natural(boundary)),
        Err(reason @ (Error::Layout | Error::Corners(_) | Error::Correspondence(_)))
            if loops[0].coedges.len() >= 3 =>
        {
            let axis = trace::closed_axis(net, &mut work)
                .map_err(|e| fail(if e == Error::Closure { reason } else { e }))?;
            let mut attempt = |upper| {
                trace::rings(
                    net,
                    face.sense,
                    body.vertices(),
                    body.edges(),
                    loops,
                    max_gap,
                    axis.map(|axis| trace::Cut { axis, upper }),
                    &mut work,
                )
            };
            // Identical seam controls tie in the nearest-control search.
            // Try the other copy for the whole face under the same budget.
            let (rings, gap) = match attempt(false) {
                Err(Error::Layout | Error::Corners(_) | Error::Correspondence(_))
                    if axis.is_some() =>
                {
                    attempt(true)
                }
                result => result,
            }
            .map_err(fail)?;
            let clearance = axis.map_or(f64::INFINITY, |k| {
                trace::clearance(&rings, k, net.domain()[k])
            });
            if clearance <= 0. {
                return Err(fail(Error::Closure));
            }
            (gap, Patch::Trimmed { rings, clearance })
        }
        Err(e) => return Err(fail(e)),
    };
    let [u, v] = net.orders();
    let mut scratch = EnclosureScratch::new(u.max(v) as usize).map_err(|e| fail(e.into()))?;
    let SurfaceRegularity::Regular { collapsed: [u, v] } = net
        .regularity(&mut scratch, || budget.enclosure())
        .map_err(|e| fail(e.into()))?
    else {
        return Err(BodyError::NonRegularSurface { face: id });
    };
    for (i, collapsed) in [v[0], u[1], v[1], u[0]].into_iter().enumerate() {
        if collapsed
            != matches!(&matched, Patch::Natural(b) if matches!(b.sides[i], SplineSide::Pole))
        {
            return Err(fail(Error::Closure));
        }
    }
    Ok((loops.iter().map(|l| l.coedges.len()).sum(), gap, matched))
}
