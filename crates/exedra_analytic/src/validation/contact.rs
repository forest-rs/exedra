// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use crate::{
    body::{Body, Coedge, EdgeId, FaceId, VertexId},
    geometry::{Curve, Surface},
};
use alloc::{vec, vec::Vec};
use exedra_math::predicates::{
    MAX_COORDINATE, Orientation as Turn, Orientation3d as Side, orient2d, orient3d,
};

type Point = [f64; 3];

/// Exact contact of two convex polygons at their stored vertex positions.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PolygonContact {
    /// The closed polygons have no common point.
    Separated,
    /// Their only contact is this shared topological vertex.
    SharedVertex(VertexId),
    /// Their only contact is this shared topological edge.
    SharedEdge(EdgeId),
    /// A point or segment outside shared topology, without interior intersection.
    Touching,
    /// Noncoplanar relative interiors meet along a segment.
    Crossing,
    /// Coplanar relative interiors share positive area.
    Overlap,
}

/// Why a native polygon pair could not be classified.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PolygonContactError {
    /// The pair repeats a face or contains a face outside this body.
    InvalidPair([FaceId; 2]),
    /// The face is outside the supported polygon subset.
    Unsupported(FaceId),
    /// Insufficient remaining corner-pair budget.
    WorkLimit,
}

impl core::fmt::Display for PolygonContactError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::InvalidPair(pair) => write!(f, "invalid polygon pair {pair:?}"),
            Self::Unsupported(id) => write!(f, "unsupported polygon on {id:?}"),
            Self::WorkLimit => f.write_str("polygon contact budget exhausted"),
        }
    }
}
impl core::error::Error for PolygonContactError {}

use PolygonContactError as Error;

/// Classify candidate pairs from [`crate::bounds::FaceIndex`] on the same body.
///
/// Admits plane faces with one strictly convex loop of straight edges and
/// exactly coplanar native vertices within the predicate coordinate range.
/// Uses exact orientation signs on the original f64 coordinates, without
/// tessellation, welding, projection onto a fitted plane or a gap tolerance.
/// The polygon is defined by the authoritative vertices. Agreement of curves
/// and chart trims with that polygon remains a separate local check.
///
/// Caches one preparation result per visited face. The query borrows topology
/// and allocates one table at creation. Individual calls allocate nothing.
#[derive(Debug)]
pub struct PolygonContacts<'a, F = (), E = ()> {
    body: &'a Body<F, E>,
    cache: Vec<Prepared>,
    remaining: usize,
}

#[derive(Clone, Copy, Debug)]
enum Prepared {
    Unknown,
    Unsupported,
    Ready { axis: usize, turn: Turn },
}

impl<'a, F, E> PolygonContacts<'a, F, E> {
    /// Charge n² corner pairs once per attempted n-gon preparation and
    /// n × m for each admitted pair. This bounds predicate work even for
    /// unsorted or repeated queries.
    #[must_use]
    pub fn new(body: &'a Body<F, E>, max_corner_pairs: usize) -> Self {
        Self {
            body,
            cache: vec![Prepared::Unknown; body.faces().len()],
            remaining: max_corner_pairs,
        }
    }

    /// Unspent corner-pair budget.
    #[must_use]
    pub fn remaining(&self) -> usize {
        self.remaining
    }

    fn charge(&mut self, a: usize, b: usize) -> Result<(), Error> {
        self.remaining = self
            .remaining
            .checked_sub(a.checked_mul(b).ok_or(Error::WorkLimit)?)
            .ok_or(Error::WorkLimit)?;
        Ok(())
    }

    fn polygon(&mut self, id: FaceId) -> Result<Polygon<'a, F, E>, Error> {
        let body = self.body;
        let face = &body.faces()[id.index()];
        if !matches!(face.surface, Surface::Plane(_)) || face.loops.len() != 1 {
            return Err(Error::Unsupported(id));
        }
        let ring = &body.loops()[face.loops[0].index()].coedges;
        let mut p = Polygon {
            body,
            ring,
            axis: 0,
            turn: Turn::Collinear,
        };
        if matches!(self.cache[id.index()], Prepared::Unknown) {
            self.charge(ring.len(), ring.len())?;
            self.cache[id.index()] = p.prepare().unwrap_or(Prepared::Unsupported);
        }
        let Prepared::Ready { axis, turn } = self.cache[id.index()] else {
            return Err(Error::Unsupported(id));
        };
        p.axis = axis;
        p.turn = turn;
        Ok(p)
    }

    /// Classify two distinct faces. Shared geometry requires shared IDs.
    ///
    /// # Errors
    /// Reports invalid pairs, unsupported polygons and exhausted work
    /// separately. An error never establishes separation.
    pub fn classify(&mut self, pair: [FaceId; 2]) -> Result<PolygonContact, Error> {
        let [a, b] = pair;
        if a == b || pair.iter().any(|id| id.index() >= self.cache.len()) {
            return Err(Error::InvalidPair(pair));
        }
        let a = self.polygon(a)?;
        let b = self.polygon(b)?;
        self.charge(a.ring.len(), b.ring.len())?;
        Ok(classify(&a, &b))
    }
}

struct Polygon<'a, F, E> {
    body: &'a Body<F, E>,
    ring: &'a [Coedge],
    axis: usize,
    turn: Turn,
}

impl<F, E> Polygon<'_, F, E> {
    fn vertex(&self, i: usize) -> VertexId {
        self.body
            .coedge_vertices(self.ring[i])
            .expect("checked edge")[0]
    }
    fn point(&self, i: usize) -> Point {
        self.body.vertices()[self.vertex(i).index()]
    }
    fn edges(&self) -> impl Iterator<Item = (usize, Point, Point)> + '_ {
        (0..self.ring.len()).map(|i| (i, self.point(i), self.point((i + 1) % self.ring.len())))
    }
    fn side(&self, p: Point) -> Side {
        orient3d(self.point(0), self.point(1), self.point(2), p)
    }
    fn orientation(&self, a: Point, b: Point, p: Point) -> Turn {
        let project = |x: Point| [x[(self.axis + 1) % 3], x[(self.axis + 2) % 3]];
        orient2d(project(a), project(b), project(p))
    }
    fn prepare(&mut self) -> Option<Prepared> {
        if self.ring.len() < 3 {
            return None;
        }
        for (i, co) in self.ring.iter().enumerate() {
            if !matches!(
                self.body.edges()[co.edge.index()].regular(),
                Some((Curve::Line(_), _))
            ) || self.point(i).iter().any(|v| v.abs() > MAX_COORDINATE)
            {
                return None;
            }
        }
        for axis in 0..3 {
            self.axis = axis;
            self.turn = self.orientation(self.point(0), self.point(1), self.point(2));
            if self.turn != Turn::Collinear {
                break;
            }
        }
        if self.turn == Turn::Collinear {
            return None;
        }
        if (3..self.ring.len()).any(|i| self.side(self.point(i)) != Side::Coplanar) {
            return None;
        }
        // Consecutive turns alone would also admit a star polygon.
        for (i, p, q) in self.edges() {
            for j in 0..self.ring.len() {
                if j != i
                    && j != (i + 1) % self.ring.len()
                    && self.orientation(p, q, self.point(j)) != self.turn
                {
                    return None;
                }
            }
        }
        Some(Prepared::Ready {
            axis: self.axis,
            turn: self.turn,
        })
    }

    // A supporting edge separating the two open polygons rules out area
    // overlap. Test the edges of both operands in the coplanar case.
    fn separates(&self, other: &Self) -> bool {
        self.edges().any(|(_, p, q)| {
            (0..other.ring.len()).all(|j| self.orientation(p, q, other.point(j)) != self.turn)
        })
    }

    // A vertex lies on the plane. Return whether it is strictly inside,
    // or None if it is outside the closed polygon.
    fn contains(&self, p: Point) -> Option<bool> {
        let mut strict = true;
        for (_, a, b) in self.edges() {
            match self.orientation(a, b, p) {
                Turn::Collinear => strict = false,
                t if t == self.turn => (),
                _ => return None,
            }
        }
        Some(strict)
    }

    // When pq crosses the plane, its intersection is in the closed
    // polygon iff every directed edge sees the line from the same side.
    // A zero marks a hit on the boundary. Never construct a rounded hit.
    fn pierced(&self, p: Point, q: Point) -> Option<bool> {
        let mut sides = Sides::default();
        let mut strict = true;
        for (_, a, b) in self.edges() {
            let side = orient3d(p, q, a, b);
            sides.add(side);
            if sides.straddles() {
                return None;
            }
            strict &= side != Side::Coplanar;
        }
        Some(strict)
    }

    fn section(&self, other: &Self) -> Section {
        let mut hits = Section::default();
        let mut side = other.side(self.point(0));
        for (i, p, q) in self.edges() {
            let next = other.side(q);
            hits.sides.add(side);
            if side == Side::Coplanar {
                if let Some(strict) = other.contains(p) {
                    hits.record(strict, Some(self.vertex(i)));
                }
            } else if next != Side::Coplanar
                && next != side
                && let Some(strict) = other.pierced(p, q)
            {
                hits.record(strict, None);
            }
            side = next;
        }
        hits
    }
}

#[derive(Default)]
struct Sides {
    above: bool,
    below: bool,
}

impl Sides {
    fn add(&mut self, side: Side) {
        self.above |= side == Side::Above;
        self.below |= side == Side::Below;
    }
    fn straddles(&self) -> bool {
        self.above && self.below
    }
}

#[derive(Default)]
struct Section {
    sides: Sides,
    count: usize,
    interior: bool,
    vertex: Option<VertexId>,
}

impl Section {
    fn record(&mut self, strict: bool, vertex: Option<VertexId>) {
        self.count += 1;
        self.interior |= strict;
        self.vertex = vertex;
    }
}

fn classify<F, E>(a: &Polygon<'_, F, E>, b: &Polygon<'_, F, E>) -> PolygonContact {
    use PolygonContact as Contact;
    let coplanar = (0..3).all(|i| a.side(b.point(i)) == Side::Coplanar);
    if coplanar && !a.separates(b) && !b.separates(a) {
        return Contact::Overlap;
    }
    // With positive-area overlap excluded, convexity confines the
    // intersection of edge neighbours to their common edge.
    if let Some(co) = a
        .ring
        .iter()
        .find(|x| b.ring.iter().any(|y| x.edge == y.edge))
    {
        return Contact::SharedEdge(co.edge);
    }
    let x = a.section(b);
    let y = b.section(a);
    if x.count + y.count == 0 {
        return Contact::Separated;
    }
    // On the intersection line each polygon cuts a closed interval. If
    // both planes cut through the interiors, the intervals overlap in
    // positive length iff one endpoint is strictly inside or both endpoints
    // of one interval are included (also covers identical intervals).
    if x.sides.straddles()
        && y.sides.straddles()
        && (x.interior || y.interior || x.count == 2 || y.count == 2)
    {
        return Contact::Crossing;
    }
    if x.count == 1
        && y.count == 1
        && let Some(id) = x.vertex
        && y.vertex == Some(id)
    {
        return Contact::SharedVertex(id);
    }
    Contact::Touching
}
