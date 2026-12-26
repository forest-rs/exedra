// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::{
    Closest, Point, SurfaceDistance, SurfaceDistanceError as Error, SurfaceSide, Triangle,
    TriangleRelation, contact, validate,
};
use alloc::{borrow::Cow, collections::BinaryHeap, vec::Vec};

mod deviation;
pub use deviation::{DirectedDeviation, SurfaceDeviation};

mod shell;
pub use shell::{
    ShellContact, ShellError, ShellInspection, ShellOrientation, inspect_indexed_shell,
    orient_indexed_shell,
};

mod placed;
mod polygons;
pub use placed::PlacedSurface;
pub use polygons::{
    PolygonIntersection, PolygonIntersections, PolygonRemovalPreview, PolygonSurface,
    PolygonSurfaceError,
};

/// A pair whose triangle interiors intersect. Row numbers refer to the
/// supplied slice, even for triangles with identical coordinates.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct TriangleIntersection {
    /// Smaller source row.
    pub first: usize,
    /// Larger source row.
    pub second: usize,
    /// Either [`TriangleRelation::Crossing`] or [`TriangleRelation::CoplanarOverlap`].
    pub relation: TriangleRelation,
}

/// Counts over the whole surface, with independently bounded source evidence.
#[derive(Debug, PartialEq, Eq)]
#[non_exhaustive]
pub struct SurfaceIntersections {
    /// Pairs crossing through both relative interiors.
    pub crossings: usize,
    /// Coplanar pairs with positive common area, including duplicate triangles.
    pub coplanar_overlaps: usize,
    /// Distinct unordered pairs tested after box rejection.
    pub pairs_examined: usize,
    /// First intersecting pairs in lexicographic source order.
    pub examples: Vec<TriangleIntersection>,
}

/// A reusable bounding volume hierarchy over borrowed or owned triangle rows.
///
/// The index stores bounds and row numbers. It leaves the input in source
/// order. Build a fresh index when the coordinates or row order change.
/// Construction takes O(n log n) time and O(n) space. Queries can still
/// visit every pair when many boxes overlap.
///
/// ```
/// use exedra_mesh_ops::measure::{SurfaceIndex, SurfaceDistanceError};
/// let triangle = [[0.,0.,0.],[1.,0.,0.],[0.,1.,0.]];
/// let rows = [triangle, triangle];
/// let surface = SurfaceIndex::new(&rows)?;
/// let report = surface.interior_intersections(1, 1)?;
/// assert_eq!(report.coplanar_overlaps, 1);
/// let pair = report.examples[0];
/// assert_eq!((pair.first, pair.second), (0,1));
/// # Ok::<(), SurfaceDistanceError>(())
/// ```
#[derive(Debug)]
pub struct SurfaceIndex<'a> {
    triangles: Cow<'a, [Triangle]>,
    rows: Vec<usize>,
    nodes: Vec<Node>,
}

impl SurfaceIndex<'static> {
    /// Take ownership of generated triangle rows without copying them.
    ///
    /// # Errors
    ///
    /// Applies the same checks as [`Self::new`].
    pub fn from_owned(triangles: Vec<Triangle>) -> Result<Self, Error> {
        Self::build(Cow::Owned(triangles))
    }
}

impl<'a> SurfaceIndex<'a> {
    /// Index a nonempty surface in one Cartesian coordinate frame.
    ///
    /// # Errors
    ///
    /// Uses the geometry checks of [`super::surface_distance`]. The single
    /// input is identified by [`SurfaceSide::First`].
    pub fn new(triangles: &'a [Triangle]) -> Result<Self, Error> {
        Self::build(Cow::Borrowed(triangles))
    }

    fn build(triangles: Cow<'a, [Triangle]>) -> Result<Self, Error> {
        if triangles.is_empty() {
            return Err(Error::Empty(SurfaceSide::First));
        }
        validate(&triangles, SurfaceSide::First)?;
        let mut rows: Vec<_> = (0..triangles.len()).collect();
        let mut nodes = Vec::with_capacity(2 * rows.len().div_ceil(LEAF).next_power_of_two() - 1);
        build(&mut nodes, &triangles, &mut rows, 0);
        Ok(Self {
            triangles,
            rows,
            nodes,
        })
    }

    /// Closest pair in a common frame and unit. Uses the witness, rounding
    /// and tie rules of [`super::surface_distance`]. Includes touching pairs
    /// and identical rows. Repeated queries allocate no heap storage.
    ///
    /// # Errors
    ///
    /// Returns [`Error::SearchLimit`] if more than `max_pairs` narrow-phase
    /// tests are needed, or [`Error::Unresolved`] for an unreliable tested
    /// pair. Pruned pairs are never evaluated. Neither error yields a minimum.
    pub fn distance(&self, other: &Self, max_pairs: usize) -> Result<SurfaceDistance, Error> {
        let swapped = self.triangles > other.triangles;
        let (a, b) = if swapped {
            (other, self)
        } else {
            (self, other)
        };
        // Keep near ties and gaps near the witness resolution limit. This
        // padding affects pruning only, never classification or distances.
        let slack =
            1024.0 * f64::EPSILON * a.nodes[0].bounds.scale().max(b.nodes[0].bounds.scale());
        let mut search = Closest::default();
        let mut limit = f64::INFINITY;
        for (i, t) in a.triangles.iter().enumerate() {
            b.visit(0, Bounds::of(t), &mut limit, &mut |j| {
                if search.examined == max_pairs {
                    return Err(Error::SearchLimit {
                        examined: max_pairs,
                    });
                }
                search.test(i, t, j, &b.triangles[j], swapped)?;
                let radius = search.best.as_ref().expect("tested a pair").distance + slack;
                Ok(radius * radius)
            })?;
        }
        Ok(search.finish(swapped))
    }

    /// Count every unordered pair whose relative interiors intersect.
    ///
    /// Shared vertices, shared edges and other boundary-only contacts
    /// (including T-junctions) are excluded. Overlapping neighbors still
    /// count. A clean report cannot establish manifoldness or solidity.
    /// The exact orientation tests require no rounded witness construction.
    /// Pass zero for `max_examples` for allocation-free counts, or retain
    /// up to that many source pairs. A pair can be measured separately
    /// with [`super::surface_distance`] to reconstruct a location.
    ///
    /// # Errors
    ///
    /// Returns [`Error::SearchLimit`] without partial counts if more than
    /// `max_pairs` pairs of overlapping closed boxes need classification.
    pub fn interior_intersections(
        &self,
        max_pairs: usize,
        max_examples: usize,
    ) -> Result<SurfaceIntersections, Error> {
        let mut counts = Counts::default();
        self.overlaps(|first, second, a, b| {
            counts.charge(max_pairs)?;
            if let Some(relation) = contact::interior_relation(a, b, [0; 2]) {
                counts.record(first, second, relation, max_examples);
            }
            Ok(())
        })?;
        Ok(counts.finish())
    }

    fn overlaps(
        &self,
        mut test: impl FnMut(usize, usize, &Triangle, &Triangle) -> Result<(), Error>,
    ) -> Result<(), Error> {
        for (first, a) in self.triangles.iter().enumerate() {
            self.visit(0, Bounds::of(a), &mut 0.0, &mut |second| {
                if first < second {
                    test(first, second, a, &self.triangles[second])?;
                }
                Ok(0.)
            })?;
        }
        Ok(())
    }

    // Visit the nearer child first. Recheck the other after the radius
    // shrinks. For a zero radius check closed boxes without squaring.
    fn visit(
        &self,
        node: usize,
        query: Bounds,
        limit: &mut f64,
        test: &mut impl FnMut(usize) -> Result<f64, Error>,
    ) -> Result<(), Error> {
        match self.nodes[node].kind {
            Kind::Leaf { start, len } => {
                for &row in &self.rows[start..start + len] {
                    if query.gap_squared(Bounds::of(&self.triangles[row]), *limit) <= *limit {
                        *limit = test(row)?;
                    }
                }
            }
            Kind::Branch(children) => {
                let mut order =
                    children.map(|i| (query.gap_squared(self.nodes[i].bounds, *limit), i));
                if order[1].0 < order[0].0 {
                    order.swap(0, 1);
                }
                for (gap, child) in order {
                    if gap <= *limit {
                        self.visit(child, query, limit, test)?;
                    }
                }
            }
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Copy)]
struct Bounds {
    lo: Point,
    hi: Point,
}

impl Bounds {
    fn of(t: &Triangle) -> Self {
        Self {
            lo: core::array::from_fn(|i| t[0][i].min(t[1][i]).min(t[2][i])),
            hi: core::array::from_fn(|i| t[0][i].max(t[1][i]).max(t[2][i])),
        }
    }

    fn scale(self) -> f64 {
        self.lo
            .into_iter()
            .chain(self.hi)
            .fold(0.0, |m, x| m.max(x.abs()))
    }

    fn gap_squared(self, other: Self, limit: f64) -> f64 {
        if limit == 0.0 {
            // Squaring a tiny but positive separation can underflow.
            return if (0..3).any(|i| self.lo[i] > other.hi[i] || other.lo[i] > self.hi[i]) {
                f64::INFINITY
            } else {
                0.0
            };
        }
        (0..3)
            .map(|i| {
                let d = (self.lo[i] - other.hi[i])
                    .max(other.lo[i] - self.hi[i])
                    .max(0.0);
                d * d
            })
            .sum()
    }
}

const LEAF: usize = 4;
#[derive(Debug)]
struct Node {
    bounds: Bounds,
    kind: Kind,
}
#[derive(Debug)]
enum Kind {
    Leaf { start: usize, len: usize },
    Branch([usize; 2]),
}

fn build(nodes: &mut Vec<Node>, triangles: &[Triangle], rows: &mut [usize], start: usize) -> usize {
    let mut bounds = Bounds::of(&triangles[rows[0]]);
    for &row in &rows[1..] {
        let b = Bounds::of(&triangles[row]);
        for i in 0..3 {
            bounds.lo[i] = bounds.lo[i].min(b.lo[i]);
            bounds.hi[i] = bounds.hi[i].max(b.hi[i]);
        }
    }
    let id = nodes.len();
    nodes.push(Node {
        bounds,
        kind: Kind::Leaf {
            start,
            len: rows.len(),
        },
    });
    if rows.len() > LEAF {
        let width = |i: usize| bounds.hi[i] - bounds.lo[i];
        let axis = (0..3)
            .max_by(|&i, &j| width(i).total_cmp(&width(j)))
            .unwrap();
        let key = |row: usize| triangles[row].iter().map(|p| p[axis]).sum::<f64>();
        let mid = rows.len() / 2;
        rows.select_nth_unstable_by(mid, |&a, &b| key(a).total_cmp(&key(b)).then(a.cmp(&b)));
        let (left, right) = rows.split_at_mut(mid);
        nodes[id].kind = Kind::Branch([
            build(nodes, triangles, left, start),
            build(nodes, triangles, right, start + mid),
        ]);
    } else {
        rows.sort_unstable();
    }
    id
}

#[derive(Default)]
struct Counts {
    touches: usize,
    crossings: usize,
    coplanar_overlaps: usize,
    pairs_examined: usize,
    examples: BinaryHeap<TriangleIntersection>,
}

impl Counts {
    fn charge(&mut self, max_pairs: usize) -> Result<(), Error> {
        if self.pairs_examined == max_pairs {
            return Err(Error::SearchLimit {
                examined: max_pairs,
            });
        }
        self.pairs_examined += 1;
        Ok(())
    }

    fn record(
        &mut self,
        first: usize,
        second: usize,
        relation: TriangleRelation,
        max_examples: usize,
    ) {
        match relation {
            TriangleRelation::Crossing => self.crossings += 1,
            TriangleRelation::CoplanarOverlap => self.coplanar_overlaps += 1,
            TriangleRelation::Touching => self.touches += 1,
            TriangleRelation::Separated => return,
        }
        let hit = TriangleIntersection {
            first,
            second,
            relation,
        };
        if self.examples.len() < max_examples {
            self.examples.push(hit);
        } else if let Some(mut last) = self.examples.peek_mut()
            && hit < *last
        {
            *last = hit;
        }
    }

    fn finish(self) -> SurfaceIntersections {
        SurfaceIntersections {
            crossings: self.crossings,
            coplanar_overlaps: self.coplanar_overlaps,
            pairs_examined: self.pairs_examined,
            examples: self.examples.into_sorted_vec(),
        }
    }
}
