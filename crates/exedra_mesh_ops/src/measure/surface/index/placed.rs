// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::super::validate_triangle;
use super::{
    Bounds, Closest, Error, Kind, Point, SurfaceDistance, SurfaceIndex, SurfaceSide, Triangle,
};
use exedra_math::Placement3;

/// An affine view of one local hierarchy in world coordinates.
/// Create with [`SurfaceIndex::placed`]. Views and searches allocate nothing.
#[derive(Clone, Copy, Debug)]
pub struct PlacedSurface<'a> {
    index: &'a SurfaceIndex<'a>,
    world: Placement3,
    bounds: Bounds,
}

impl SurfaceIndex<'_> {
    /// Place the index without transforming or copying its triangle buffer.
    /// Reflection, shear and nonuniform scale are supported.
    ///
    /// # Errors
    ///
    /// Returns [`Error::InvalidPlacement`] for a nonfinite transform, a zero
    /// or nonfinite computed determinant, or a transformed root box outside
    /// the coordinate envelope of [`crate::measure::surface_distance`].
    pub fn placed(&self, world: Placement3) -> Result<PlacedSurface<'_>, Error> {
        let det = world.linear_determinant();
        let bounds = self.nodes[0].bounds.transformed(&world);
        if !world.is_finite()
            || !det.is_finite()
            || det == 0.0
            || bounds
                .lo
                .into_iter()
                .chain(bounds.hi)
                .any(|x| !x.is_finite() || x.abs() > 1e50)
        {
            return Err(Error::InvalidPlacement);
        }
        Ok(PlacedSurface {
            index: self,
            world,
            bounds,
        })
    }
}

impl Bounds {
    // Extremize each product independently, in transform_point evaluation order.
    fn transformed(self, world: &Placement3) -> Self {
        let extreme = |choose: fn(f64, f64) -> f64| {
            world.rows.map(|r| {
                let term = |i: usize| choose(r[i] * self.lo[i], r[i] * self.hi[i]);
                term(0) + term(1) + term(2) + r[3]
            })
        };
        Self {
            lo: extreme(f64::min),
            hi: extreme(f64::max),
        }
    }
}

impl PlacedSurface<'_> {
    /// Minimum and maximum corners of the enclosing world box.
    #[must_use]
    pub fn bounds(&self) -> (Point, Point) {
        (self.bounds.lo, self.bounds.hi)
    }

    fn transform(&self, t: &Triangle) -> Triangle {
        t.map(|p| self.world.transform_point(p))
    }

    /// Find the closest pair in world units. Witness rows and corner order
    /// remain local. Contact and tie rules apply to the rounded world rows
    /// exactly as in [`crate::measure::surface_distance`].
    ///
    /// Traverses both hierarchies with logarithmic stack space. Comparing
    /// the row sequences for ties can scan a shared prefix. Overlapping
    /// boxes can still require testing every pair.
    ///
    /// # Errors
    ///
    /// Refuses an incomplete search at the triangle pair limit. Checks
    /// transformed geometry only for tested pairs. A collapse or unresolved
    /// witness there fails the query, even after finding a candidate.
    pub fn distance(&self, other: &Self, max_pairs: usize) -> Result<SurfaceDistance, Error> {
        let swapped = self
            .index
            .triangles
            .iter()
            .map(|t| self.transform(t))
            .gt(other.index.triangles.iter().map(|t| other.transform(t)));
        let (a, b) = if swapped {
            (other, self)
        } else {
            (self, other)
        };
        let mut search = Search {
            views: [a, b],
            swapped,
            max_pairs,
            closest: Closest::default(),
            slack: 1024.0 * f64::EPSILON * a.bounds.scale().max(b.bounds.scale()),
            limit: f64::INFINITY,
        };
        search.visit([0, 0], [a.bounds, b.bounds])?;
        Ok(search.closest.finish(swapped))
    }
}

struct Search<'a> {
    views: [&'a PlacedSurface<'a>; 2],
    swapped: bool,
    max_pairs: usize,
    closest: Closest,
    slack: f64,
    limit: f64,
}

impl Search<'_> {
    fn visit(&mut self, ids: [usize; 2], boxes: [Bounds; 2]) -> Result<(), Error> {
        let [a, b] = self.views;
        let left = &a.index.nodes[ids[0]].kind;
        let right = &b.index.nodes[ids[1]].kind;
        let (side, children) = match (left, right) {
            (Kind::Leaf { start: i, len: m }, Kind::Leaf { start: j, len: n }) => {
                let (first, second) = if self.swapped {
                    (SurfaceSide::Second, SurfaceSide::First)
                } else {
                    (SurfaceSide::First, SurfaceSide::Second)
                };
                // Validate each participating row once per leaf pair. Defer
                // validation until after pruning and the budget check.
                let mut checked_right = [false; super::LEAF];
                for &x in &a.index.rows[*i..i + m] {
                    let mut checked_left = false;
                    let t = a.transform(&a.index.triangles[x]);
                    let bounds = Bounds::of(&t);
                    if bounds.gap_squared(boxes[1], self.limit) > self.limit {
                        continue;
                    }
                    for (checked, &y) in checked_right.iter_mut().zip(&b.index.rows[*j..j + n]) {
                        let u = b.transform(&b.index.triangles[y]);
                        if bounds.gap_squared(Bounds::of(&u), self.limit) > self.limit {
                            continue;
                        }
                        if self.closest.examined == self.max_pairs {
                            return Err(Error::SearchLimit {
                                examined: self.max_pairs,
                            });
                        }
                        if !checked_left {
                            validate_triangle(&t, first, x)?;
                            checked_left = true;
                        }
                        if !*checked {
                            validate_triangle(&u, second, y)?;
                            *checked = true;
                        }
                        self.closest.test(x, &t, y, &u, self.swapped)?;
                        let radius = self.closest.best.as_ref().unwrap().distance + self.slack;
                        self.limit = radius * radius;
                    }
                }
                return Ok(());
            }
            (Kind::Branch(l), Kind::Branch(r)) => {
                let width = |b: Bounds| (0..3).map(|i| b.hi[i] - b.lo[i]).fold(0., f64::max);
                if width(boxes[0]) >= width(boxes[1]) {
                    (0, l)
                } else {
                    (1, r)
                }
            }
            (Kind::Branch(l), _) => (0, l),
            (_, Kind::Branch(r)) => (1, r),
        };
        let view = self.views[side];
        let mut order = children.map(|id| {
            let bounds = view.index.nodes[id].bounds.transformed(&view.world);
            (bounds.gap_squared(boxes[1 - side], self.limit), id, bounds)
        });
        if order[1].0 < order[0].0 {
            order.swap(0, 1);
        }
        for (gap, id, bounds) in order {
            if gap <= self.limit {
                let (mut next, mut next_boxes) = (ids, boxes);
                next[side] = id;
                next_boxes[side] = bounds;
                self.visit(next, next_boxes)?;
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::measure::surface_distance;
    use alloc::vec::Vec;

    #[test]
    fn affine_views_match_exhaustive_world_witnesses_in_both_orders() {
        let rows: Vec<_> = (0..39)
            .map(|i| {
                let x = f64::from(i * 3);
                [[x, 0., 0.], [x + 1., 0., 0.], [x, 1., 0.]]
            })
            .collect();
        let index = SurfaceIndex::new(&rows).unwrap();
        let owned = SurfaceIndex::from_owned(rows.clone()).unwrap();
        let mirror = Placement3 {
            rows: [[-1., 0.25, 0., 61.], [0., 2., 0., 0.], [0., 0., 0.5, 1.]],
        };
        for world in [
            mirror,
            Placement3::IDENTITY,
            Placement3::rotate_z_then_translate(0.34, 2., 4., 5.),
        ] {
            let transformed: Vec<_> = rows
                .iter()
                .map(|t| t.map(|p| world.transform_point(p)))
                .collect();
            let a = owned.placed(world).unwrap();
            let b = index.placed(Placement3::IDENTITY).unwrap();
            let (min, max) = a.bounds();
            assert!(
                transformed
                    .iter()
                    .flatten()
                    .all(|p| (0..3).all(|i| min[i] <= p[i] && p[i] <= max[i]))
            );
            let mut expected = surface_distance(&transformed, &rows, usize::MAX).unwrap();
            let actual = a.distance(&b, usize::MAX).unwrap();
            assert!(actual.pairs_examined < expected.pairs_examined / 4);
            expected.pairs_examined = actual.pairs_examined;
            assert_eq!(actual, expected);
            core::mem::swap(&mut expected.first, &mut expected.second);
            assert_eq!(b.distance(&a, actual.pairs_examined).unwrap(), expected);
            let examined = actual.pairs_examined - 1;
            assert_eq!(
                a.distance(&b, examined),
                Err(Error::SearchLimit { examined })
            );
        }
    }

    #[test]
    fn invalid_bounds_and_collapsed_world_rows_are_refused() {
        let rows = [[[0., 0., 0.], [1., 0., 0.], [0., 1., 0.]]];
        let index = SurfaceIndex::new(&rows).unwrap();
        for world in [
            Placement3 { rows: [[0.; 4]; 3] },
            Placement3::translate(f64::NAN, 0., 0.),
            Placement3::translate(1e51, 0., 0.),
        ] {
            assert_eq!(index.placed(world).unwrap_err(), Error::InvalidPlacement);
        }
        let a = index.placed(Placement3::translate(1e20, 0., 0.)).unwrap();
        let b = index.placed(Placement3::IDENTITY).unwrap();
        assert_eq!(
            a.distance(&b, 1),
            Err(Error::Degenerate {
                side: SurfaceSide::First,
                triangle: 0
            })
        );
    }
}
