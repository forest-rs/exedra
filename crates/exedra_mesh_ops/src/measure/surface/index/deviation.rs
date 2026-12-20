// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::super::{SurfaceWitness, TriangleSupport, metric};
use super::{Bounds, Error, Point, SurfaceIndex, Triangle};
use core::num::NonZeroU16;
use exedra_math::{dot, norm, sub};

/// Largest sampled distance from one triangle surface to another.
#[derive(Clone, Copy, Debug, PartialEq)]
#[non_exhaustive]
pub struct DirectedDeviation {
    /// Sample with the largest distance to the target.
    pub sample: SurfaceWitness,
    /// Closest point on the target to that sample.
    pub nearest: SurfaceWitness,
    /// Euclidean separation of the two witnesses, in input units.
    pub distance: f64,
    /// Longest source triangle edge divided by the subdivision count.
    /// A coarse span can hide a large deviation between samples.
    pub sample_span: f64,
    /// Number of samples, including repeated points on shared edges.
    pub samples: usize,
    /// Sample and target triangle pairs measured after spatial pruning.
    pub tests: usize,
}

/// Two directed estimates of surface deviation in a shared frame.
#[derive(Clone, Copy, Debug, PartialEq)]
#[non_exhaustive]
pub struct SurfaceDeviation {
    /// Samples on the first surface, nearest points on the second.
    pub forward: DirectedDeviation,
    /// Samples on the second surface, nearest points on the first.
    pub reverse: DirectedDeviation,
}

impl SurfaceDeviation {
    /// Larger sampled distance across both directions in input units.
    #[must_use]
    pub fn maximum(&self) -> f64 {
        self.forward.distance.max(self.reverse.distance)
    }
}

impl SurfaceIndex<'_> {
    /// Estimate symmetric Hausdorff distance between two triangle surfaces.
    ///
    /// For each source sample, find the nearest point on the entire target
    /// surface. Keep the largest such gap, then repeat with roles reversed.
    /// A removed feature may only appear in the forward measurement. A new
    /// bridge across a hole may only appear in reverse.
    ///
    /// Subdividing each triangle edge into `n` equal parts gives a barycentric
    /// grid of `(n + 1) * (n + 2) / 2` samples per triangle. Use `1` for the
    /// vertices, `2` to add edge midpoints or `3` for vertices, edge
    /// thirds and the centroid. Shared edges are sampled on both rows.
    /// Samples tied at the maximum prefer earlier rows, then larger first
    /// and second barycentric weights in order. Nearest ties prefer earlier
    /// target rows. The query allocates no heap storage.
    ///
    /// In exact arithmetic every source point lies within `sample_span` of
    /// a grid vertex, so the true directed maximum could exceed the sample
    /// maximum by up to that span. These rounded f64 measurements provide
    /// no certified bound. Even equal surfaces can show roundoff, and zero
    /// cannot establish equality or contact. The nearest point may lie on
    /// another shell. Check topology and attributes separately.
    ///
    /// # Errors
    ///
    /// [`Error::SearchLimit`] refuses the whole result if more than
    /// `max_tests` sample and triangle pairs are required across both
    /// directions. Overlapping bounds can force a full scan per sample.
    /// [`Error::Unresolved`] identifies inconsistent projection witnesses
    /// in original argument order.
    ///
    /// ```
    /// use core::num::NonZeroU16;
    /// use exedra_mesh_ops::measure::{SurfaceDistanceError, SurfaceIndex};
    /// let base = [[0.,0.,0.],[1.,0.,0.],[0.,1.,0.]];
    /// let raised = base.map(|[x,y,_]| [x,y,0.25]);
    /// let original = SurfaceIndex::from_owned(vec![base, raised])?;
    /// let reduced = SurfaceIndex::from_owned(vec![base])?;
    /// let report = original.sampled_deviation(&reduced, NonZeroU16::new(3).unwrap(), 40)?;
    /// assert_eq!(report.maximum(), 0.25);
    /// assert_eq!(report.forward.sample.triangle, 1);
    /// assert_eq!(report.reverse.distance, 0.);
    /// # Ok::<(), SurfaceDistanceError>(())
    /// ```
    pub fn sampled_deviation(
        &self,
        other: &Self,
        subdivisions: NonZeroU16,
        max_tests: usize,
    ) -> Result<SurfaceDeviation, Error> {
        let mut tests = 0;
        Ok(SurfaceDeviation {
            forward: self.directed(other, subdivisions.get(), &mut tests, max_tests, false)?,
            reverse: other.directed(self, subdivisions.get(), &mut tests, max_tests, true)?,
        })
    }

    fn directed(
        &self,
        target: &Self,
        n: u16,
        tests: &mut usize,
        max_tests: usize,
        reverse: bool,
    ) -> Result<DirectedDeviation, Error> {
        let start = *tests;
        let slack = 1024.
            * f64::EPSILON
            * self.nodes[0]
                .bounds
                .scale()
                .max(target.nodes[0].bounds.scale());
        let mut longest = 0.0_f64;
        let mut samples = 0;
        let mut worst: Option<DirectedDeviation> = None;
        for (triangle, t) in self.triangles.iter().enumerate() {
            for i in 0..3 {
                longest = longest.max(norm(sub(t[i], t[(i + 1) % 3])));
            }
            for i in (0..=n).rev() {
                for j in (0..=n - i).rev() {
                    let sample = interpolate(t, triangle, [i, j, n - i - j], n);
                    let point = sample.point;
                    let bounds = Bounds {
                        lo: point,
                        hi: point,
                    };
                    let mut nearest = SurfaceWitness {
                        triangle: usize::MAX,
                        ..sample
                    };
                    let mut distance = f64::INFINITY;
                    let mut limit = f64::INFINITY;
                    target.visit(0, bounds, &mut limit, &mut |row| {
                        if *tests == max_tests {
                            return Err(Error::SearchLimit { examined: *tests });
                        }
                        *tests += 1;
                        let other = &target.triangles[row];
                        let (d, w) = if t == other {
                            (0., sample)
                        } else {
                            project(point, other).ok_or_else(|| {
                                let (first, second) = if reverse {
                                    (row, triangle)
                                } else {
                                    (triangle, row)
                                };
                                Error::Unresolved { first, second }
                            })?
                        };
                        if d < distance || (d == distance && row < nearest.triangle) {
                            distance = d;
                            nearest = SurfaceWitness { triangle: row, ..w };
                        }
                        Ok((distance + slack) * (distance + slack))
                    })?;
                    samples += 1;
                    if worst.as_ref().is_none_or(|best| distance > best.distance) {
                        worst = Some(DirectedDeviation {
                            sample,
                            nearest,
                            distance,
                            sample_span: 0.,
                            samples: 0,
                            tests: 0,
                        });
                    }
                }
            }
        }
        Ok(DirectedDeviation {
            tests: *tests - start,
            sample_span: longest / f64::from(n),
            samples,
            ..worst.expect("nonempty surface")
        })
    }
}

fn interpolate(t: &Triangle, triangle: usize, weights: [u16; 3], n: u16) -> SurfaceWitness {
    let barycentric = weights.map(|w| f64::from(w) / f64::from(n));
    let support = if let Some(i) = weights.iter().position(|&w| w == n) {
        TriangleSupport::Vertex(i)
    } else if let Some(i) = weights.iter().position(|&w| w == 0) {
        TriangleSupport::Edge((i + 1) % 3)
    } else {
        TriangleSupport::Face
    };
    let point = core::array::from_fn(|k| {
        t[0][k] * barycentric[0] + t[1][k] * barycentric[1] + t[2][k] * barycentric[2]
    });
    SurfaceWitness {
        triangle,
        point,
        barycentric,
        support,
    }
}

// Ordinary squared distances underflow for tiny separations between
// otherwise well-conditioned surfaces. Scale only in that rare case.
fn separation(a: Point, b: Point) -> f64 {
    let d = sub(a, b);
    let squared = dot(d, d);
    if squared.is_normal() || d == [0.; 3] {
        libm::sqrt(squared)
    } else {
        libm::hypot(libm::hypot(d[0], d[1]), d[2])
    }
}

fn project(p: Point, t: &Triangle) -> Option<(f64, SurfaceWitness)> {
    let scale = p
        .into_iter()
        .fold(Bounds::of(t).scale(), |m, x| m.max(x.abs()));
    let slack = 1024. * f64::EPSILON * scale;
    let mut minimum = f64::INFINITY;
    let mut distance = f64::INFINITY;
    let mut best = None;
    metric::projections(t, p, |q| {
        let gap = separation(p, q.point);
        minimum = minimum.min(gap);
        // At the nearest point the vector toward the sample supports
        // the target. A vertex can tie a closer projection after rounding,
        // even when only the latter passes this check.
        if gap < distance
            && t.iter()
                .all(|&v| dot(sub(v, q.point), sub(p, q.point)) <= slack * scale)
        {
            distance = gap;
            best = Some(q);
        }
    });
    if distance > minimum + slack {
        return None;
    }
    Some((distance, best?))
}

#[cfg(test)]
mod tests {
    use super::*;
    use alloc::vec;
    use alloc::vec::Vec;

    const BASE: Triangle = [[0., 0., 0.], [3., 0., 0.], [0., 3., 0.]];
    const THREE: NonZeroU16 = NonZeroU16::new(3).unwrap();

    #[test]
    fn a_bridge_over_a_hole_is_visible_only_to_interior_samples() {
        let [a, b, c] = BASE;
        let mid = [[1.5, 0., 0.], [1.5, 1.5, 0.], [0., 1.5, 0.]];
        let [d, e, f] = mid;
        let holed = SurfaceIndex::from_owned(vec![[a, d, f], [b, e, d], [c, f, e]]).unwrap();
        let bridge = SurfaceIndex::new(&[BASE]).unwrap();
        for n in [1, 2] {
            let report = holed
                .sampled_deviation(&bridge, NonZeroU16::new(n).unwrap(), 60)
                .unwrap();
            assert_eq!(report.maximum(), 0.);
        }
        let report = holed.sampled_deviation(&bridge, THREE, 60).unwrap();
        assert!(report.forward.distance < 1e-15);
        assert_eq!(report.reverse.samples, 10);
        assert_eq!(report.forward.samples, 30);
        assert_eq!(report.reverse.sample.support, TriangleSupport::Face);
        assert_eq!(report.reverse.sample.point, [1., 1., 0.]);
        assert_eq!(report.reverse.nearest.point, [0.75, 0.75, 0.]);
        assert_eq!(report.reverse.nearest.support, TriangleSupport::Edge(1));
        assert_eq!(report.reverse.nearest.triangle, 0);
        assert!((report.reverse.sample_span - core::f64::consts::SQRT_2).abs() <= f64::EPSILON);
        assert_eq!(report.maximum(), core::f64::consts::SQRT_2 / 4.);
        let exchanged = bridge.sampled_deviation(&holed, THREE, 60).unwrap();
        assert_eq!(exchanged.forward, report.reverse);
        assert_eq!(exchanged.reverse, report.forward);
    }

    #[test]
    fn ties_and_budget_account_for_both_directions() {
        let upper = BASE.map(|[x, y, _]| [x, y, 1.]);
        let a = SurfaceIndex::from_owned(vec![BASE; 9]).unwrap();
        let b = SurfaceIndex::from_owned(vec![upper; 7]).unwrap();
        let required = 9 * 7 * 10 * 2;
        for examined in [0, 1, required / 2, required - 1] {
            assert_eq!(
                a.sampled_deviation(&b, THREE, examined),
                Err(Error::SearchLimit { examined })
            );
        }
        let report = a.sampled_deviation(&b, THREE, required).unwrap();
        for side in [report.forward, report.reverse] {
            assert_eq!(side.distance, 1.);
            assert_eq!(side.sample.triangle, 0);
            assert_eq!(side.sample.support, TriangleSupport::Vertex(0));
            assert_eq!(side.nearest.triangle, 0);
            assert_eq!(side.tests, required / 2);
        }
        assert_eq!(
            a.sampled_deviation(&b, NonZeroU16::MAX, 1),
            Err(Error::SearchLimit { examined: 1 })
        );
    }

    #[test]
    fn tiny_positive_gaps_survive_squared_distance_underflow() {
        let lower = SurfaceIndex::new(&[BASE]).unwrap();
        let upper = SurfaceIndex::from_owned(vec![BASE.map(|[x, y, _]| [x, y, 1e-200])]).unwrap();
        let report = lower.sampled_deviation(&upper, NonZeroU16::MIN, 6).unwrap();
        assert_eq!(report.forward.distance, 1e-200);
        assert_eq!(report.reverse.distance, 1e-200);
    }

    #[test]
    fn oblique_rows_match_a_full_scan_of_every_target() {
        let a: Vec<_> = (0..25)
            .map(|i| {
                let x = f64::from((17 * i) % 25);
                BASE.map(|[u, v, _]| [x + u, v, (u - x) * 0.25])
            })
            .collect();
        let b: Vec<_> = a
            .iter()
            .rev()
            .map(|t| t.map(|[x, y, z]| [x + 1., y - 0.2, z + 1.]))
            .collect();
        let left = SurfaceIndex::new(&a).unwrap();
        let right = SurfaceIndex::new(&b).unwrap();
        let report = left.sampled_deviation(&right, THREE, usize::MAX).unwrap();
        for (source, target, direction) in [(&a, &b, report.forward), (&b, &a, report.reverse)] {
            let mut maximum = -1.;
            for (row, t) in source.iter().enumerate() {
                for i in (0..=3).rev() {
                    for j in (0..=3 - i).rev() {
                        let sample = interpolate(t, row, [i, j, 3 - i - j], 3);
                        let (distance, index, nearest) = target
                            .iter()
                            .enumerate()
                            .map(|(index, u)| {
                                let (d, w) = project(sample.point, u).unwrap();
                                (d, index, w)
                            })
                            .min_by(|a, b| a.0.total_cmp(&b.0))
                            .unwrap();
                        if distance > maximum {
                            maximum = distance;
                            assert!(distance <= direction.distance);
                            if distance == direction.distance {
                                assert_eq!(direction.sample, sample);
                                assert_eq!(
                                    direction.nearest,
                                    SurfaceWitness {
                                        triangle: index,
                                        ..nearest
                                    }
                                );
                            }
                        }
                    }
                }
            }
            assert_eq!(maximum, direction.distance);
            assert!(direction.tests < direction.samples * target.len() / 2);
        }
    }

    #[test]
    fn rounded_vertex_tie_retains_a_supporting_edge() {
        let (gap, w) =
            project([1e-9, 0., 1.], &[[0., 0., 0.], [0., 1., 0.], [1., 0., 0.]]).unwrap();
        assert_eq!(gap, 1.);
        assert_eq!(w.support, TriangleSupport::Edge(2));
    }
}
