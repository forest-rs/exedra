// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Pointwise distance between two independently defined spline traversals.

mod trace;

use super::{
    EnclosureError as Error, EnclosureScratch, I, PreparedNurbsEnclosure, RationalControl, alpha,
    checked, fractions, next_binomial, parameter,
};

fn charge(admit: &mut impl FnMut() -> bool) -> Result<(), Error> {
    admit().then_some(()).ok_or(Error::WorkLimit)
}

fn reflect(t: I) -> I {
    I::ONE.lerp(I::ZERO, t)
}

// Return from the shared comparison parameter to one prepared traversal.
fn stretch(range: [I; 2], query: I) -> Result<[I; 2], Error> {
    if query.lo == 0. && query.hi == 1. {
        return Ok(range);
    }
    let [a, b] = range.map(|t| checked(I::p(query.lo).lerp(I::p(query.hi), t)));
    Ok([a?, b?])
}

// The two endpoints are separate intervals. Collapsing them to the outer
// hull would change the correspondence between the two curves.
#[derive(Clone, Copy)]
struct Span {
    start: I,
    end: I,
}

impl Span {
    fn overlap(self, other: Self) -> [I; 2] {
        [
            I {
                lo: self.start.lo.max(other.start.lo),
                hi: self.start.hi.max(other.start.hi),
            },
            I {
                lo: self.end.lo.min(other.end.lo),
                hi: self.end.hi.min(other.end.hi),
            },
        ]
    }
}

impl<const N: usize> PreparedNurbsEnclosure<'_, N> {
    /// Bound the distance between two spline traversals. Each interval is
    /// an increasing pair of fractions of its own prepared traversal, or
    /// a single fraction repeated. Pass `[[0., 1.]; 2]` for both full curves.
    ///
    /// The two starts correspond, as do the two ends. Between them the
    /// correspondence is linear. For a piecewise linear correspondence,
    /// call once per pair of subintervals and take the largest bound.
    ///
    /// Fractions run linearly from zero to one in each original parameter,
    /// respecting each range and reversal. Degrees and knot partitions may
    /// differ. A small bound establishes agreement throughout the interval.
    /// A large bound is inconclusive, especially for different speeds along
    /// the same path. This is not a closest-point distance. At a jump both
    /// one-sided values may contribute to the bound.
    ///
    /// Supply scratch for each curve in argument order. The query allocates
    /// nothing. Admission precedes span lookups, visits, control loads,
    /// blends and coefficient products. Work per overlapping pair is
    /// quadratic in the sum of the orders.
    ///
    /// # Errors
    /// Returns an error for invalid fractions, insufficient scratch,
    /// exhausted work or a numerical limit, including overflow in a
    /// binomial coefficient.
    pub fn traversal_gap_upper(
        &self,
        other: &Self,
        intervals: [[f64; 2]; 2],
        scratch: [&mut EnclosureScratch<N>; 2],
        mut admit: impl FnMut() -> bool,
    ) -> Result<f64, Error> {
        let [x, y] = intervals.map(fractions);
        let (x, y) = (x?, y?);
        let [a, b] = scratch;
        if N == 0 || a.row.len() < self.order() || b.row.len() < other.order() {
            return Err(Error::Capacity);
        }
        charge(&mut admit)?;
        let left = self.active(x)?;
        charge(&mut admit)?;
        let mut right = other.active(y)?.peekable();
        let mut maximum: Option<f64> = None;
        for i in left {
            charge(&mut admit)?;
            let s = self.span_fraction(i, x)?;
            // Advance only past *proven* disjoint spans. When the ordering
            // of two rounded events is ambiguous, visit both possibilities.
            while let Some(&j) = right.peek() {
                charge(&mut admit)?;
                if other.span_fraction(j, y)?.end.hi >= s.start.lo {
                    break;
                }
                right.next();
            }
            for j in right.clone() {
                charge(&mut admit)?;
                let t = other.span_fraction(j, y)?;
                if t.start.lo > s.end.hi {
                    break;
                }
                if t.end.hi < s.start.lo {
                    continue;
                }
                let range = s.overlap(t);
                self.restrict_span(i, stretch(range, x)?, a, &mut admit)?;
                other.restrict_span(j, stretch(range, y)?, b, &mut admit)?;
                let gap = difference(&a.row[..self.order()], &b.row[..other.order()], &mut admit)?;
                maximum = Some(gap.max(maximum.unwrap_or(0.)));
            }
        }
        maximum.ok_or(Error::NumericLimit)
    }

    fn active(&self, query: I) -> Result<impl Iterator<Item = usize> + Clone, Error> {
        let requested = parameter(self.range, self.reversed, query)?;
        let knots = self.source.curve().knots;
        let start = self.spans.partition_point(|&k| knots[k + 1] < requested.lo);
        let end = self.spans.partition_point(|&k| knots[k] <= requested.hi);
        Ok((0..end - start).map(move |i| {
            if self.reversed {
                end - 1 - i
            } else {
                start + i
            }
        }))
    }

    fn span_fraction(&self, index: usize, query: I) -> Result<Span, Error> {
        let knots = self.source.curve().knots;
        let k = self.spans[index];
        let [lo, hi] = self.range;
        let a = alpha(I::p(knots[k].max(lo)), lo, hi)?;
        let b = alpha(I::p(knots[k + 1].min(hi)), lo, hi)?;
        let [start, end] = if self.reversed {
            [reflect(b), reflect(a)]
        } else {
            [a, b]
        };
        if query.lo == 0. && query.hi == 1. {
            return Ok(Span { start, end });
        }
        // Express each knot in the shared parameter of this comparison.
        // A stationary traversal contributes for the entire interval.
        let relative = |v: I| {
            alpha(
                I {
                    lo: v.lo.clamp(query.lo, query.hi),
                    hi: v.hi.clamp(query.lo, query.hi),
                },
                query.lo,
                query.hi,
            )
        };
        let (start, end) = if query.lo == query.hi {
            (I::ZERO, I::ONE)
        } else {
            (relative(start)?, relative(end)?)
        };
        Ok(Span { start, end })
    }

    fn restrict_span(
        &self,
        index: usize,
        range: [I; 2],
        scratch: &mut EnclosureScratch<N>,
        admit: &mut impl FnMut() -> bool,
    ) -> Result<(), Error> {
        let knots = self.source.curve().knots;
        let k = self.spans[index];
        let (l, r) = (knots[k], knots[k + 1]);
        let [start, end] = self.range.map(I::p);
        let local = |t: I| {
            let x = checked(start.lerp(end, t))?;
            // A possible overlap may actually be empty. Clamping then
            // contributes only an extra conservative endpoint comparison.
            alpha(
                I {
                    lo: x.lo.clamp(l, r),
                    hi: x.hi.clamp(l, r),
                },
                l,
                r,
            )
        };
        let [a, b] = range;
        let (lo, hi) = if self.reversed {
            (local(reflect(b))?, local(reflect(a))?)
        } else {
            (local(a)?, local(b)?)
        };
        let n = self.order();
        // Split from the nearer end first so the second split divides
        // by a well-resolved length even at a shared knot.
        let flip = lo.hi > 0.5;
        let (lo, hi) = if flip {
            (reflect(hi), reflect(lo))
        } else {
            (lo, hi)
        };
        for j in 0..n {
            charge(admit)?;
            scratch.row[j] = self.controls[index * n + if flip { n - 1 - j } else { j }];
        }
        if lo.hi > 0. {
            scratch.split(n, lo, self.weights, admit)?;
            for j in 0..n {
                charge(admit)?;
                scratch.row[j] = scratch.right[j];
            }
        }
        if hi.lo < 1. {
            // On spans narrower than endpoint uncertainty even the
            // retained length can include zero. Every valid second cut
            // is still a convex blend, including a collapsed remainder.
            let t = if lo.hi == 1. {
                I::UNIT
            } else {
                checked((hi - lo) / (I::ONE - lo))?
                    .intersect(I::UNIT)
                    .ok_or(Error::NumericLimit)?
            };
            scratch.split(n, t, self.weights, admit)?;
            for j in 0..n {
                charge(admit)?;
                scratch.row[j] = scratch.left[j];
            }
        }
        let degree = self.source.curve().order - 1;
        let mut binomial = I::ONE;
        for (i, c) in (0..=degree).zip(&mut scratch.row) {
            charge(admit)?;
            binomial = next_binomial(binomial, degree, i)?;
            c.weight = checked(c.weight * binomial)?;
        }
        if flip != self.reversed {
            scratch.row[..n].reverse();
        }
        Ok(())
    }
}

// Subtract rational Bernstein curves over a common denominator. For
// coefficient k, each pair i+j=k contributes its scaled weight product
// times (P_i-Q_j). The common binomial divisor cancels. Positive weights
// make every difference a convex combination of these coefficient ratios.
fn difference<const N: usize>(
    a: &[RationalControl<N>],
    b: &[RationalControl<N>],
    admit: &mut impl FnMut() -> bool,
) -> Result<f64, Error> {
    let mut maximum = 0_f64;
    for k in 0..a.len() + b.len() - 1 {
        let mut numerator = [I::ZERO; N];
        let mut denominator = I::ZERO;
        for i in k.saturating_sub(b.len() - 1)..=k.min(a.len() - 1) {
            charge(admit)?;
            let (p, q) = (a[i], b[k - i]);
            let factor = p.weight * q.weight;
            denominator = denominator + factor;
            for (c, value) in numerator.iter_mut().enumerate() {
                *value = *value + factor * (p.point[c] - q.point[c]);
            }
        }
        if checked(denominator)?.lo <= 0. {
            return Err(Error::NumericLimit);
        }
        maximum = maximum.max(checked(I::norm(numerator.map(|x| x / denominator)))?.hi);
    }
    Ok(maximum)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        NurbsCurve,
        enclosure::{PreparationLimits, SourceRange},
    };
    use alloc::vec;

    pub(super) fn prepare(
        c: &NurbsCurve,
        parameters: [f64; 2],
        reversed: bool,
    ) -> PreparedNurbsEnclosure<'_> {
        PreparedNurbsEnclosure::prepare(
            c.view(),
            SourceRange {
                parameters,
                reversed,
            },
            PreparationLimits {
                max_controls: 32,
                max_work: 4096,
            },
        )
        .unwrap()
    }

    fn gap(a: &PreparedNurbsEnclosure<'_>, b: &PreparedNurbsEnclosure<'_>) -> f64 {
        let mut left = EnclosureScratch::new(a.order()).unwrap();
        let mut right = EnclosureScratch::new(b.order()).unwrap();
        a.traversal_gap_upper(b, [[0., 1.]; 2], [&mut left, &mut right], || true)
            .unwrap()
    }

    #[test]
    fn independent_knot_partitions_degrees_and_reversed_subranges() {
        let line = NurbsCurve::new(
            2,
            vec![0., 0., 1., 3., 4., 4.],
            vec![[0.; 3], [1.; 3], [3.; 3], [4.; 3]],
            None,
        )
        .unwrap();
        let quadratic = NurbsCurve::new(
            3,
            vec![10., 10., 10., 12., 12., 18., 18., 18.],
            vec![[4.; 3], [3.5; 3], [3.; 3], [1.5; 3], [0.; 3]],
            Some(vec![7.; 5]),
        )
        .unwrap();
        for (from, to) in [(0., 4.), (0.25, 3.5), (1., 3.), (0., 1.), (2.5, 4.)] {
            for reverse in [false, true] {
                let a = prepare(&line, [from, to], reverse);
                let b = prepare(&quadratic, [18. - 2. * to, 18. - 2. * from], !reverse);
                assert!(gap(&a, &b) < 1e-10);
                assert!(gap(&b, &a) < 1e-10);
                let wrong = prepare(&quadratic, [18. - 2. * to, 18. - 2. * from], reverse);
                assert!(gap(&a, &wrong) >= (to - from) * 1.7);
            }
        }
    }

    #[test]
    fn matching_endpoints_do_not_hide_a_changed_weight_or_control() {
        let curve = |y, w| {
            NurbsCurve::new(
                3,
                vec![0., 0., 0., 1., 1., 1.],
                vec![[0.; 3], [1., y, 0.], [2., 0., 0.]],
                Some(vec![1., w, 1.]),
            )
            .unwrap()
        };
        let original = curve(2., 1.);
        let a = prepare(&original, original.domain(), false);
        for changed in [curve(2., 3.), curve(3., 1.)] {
            let b = prepare(&changed, changed.domain(), false);
            // At the midpoint both changes displace y from 1 to 1.5.
            assert!(gap(&a, &b) >= 0.5);
        }
    }

    #[test]
    fn a_narrow_span_and_both_limits_at_a_jump_are_covered() {
        let t = 0.5_f64.next_up();
        let spike = NurbsCurve::new(
            2,
            vec![0., 0., 0.5, 0.5, t, t, 1., 1.],
            vec![
                [0.; 3],
                [0.; 3],
                [0., 4., 0.],
                [0., 4., 0.],
                [0.; 3],
                [0.; 3],
            ],
            None,
        )
        .unwrap();
        let zero = NurbsCurve::new(2, vec![0., 0., 1., 1.], vec![[0.; 3]; 2], None).unwrap();
        let b = prepare(&zero, zero.domain(), false);
        for range in [[0., 1.], [0., 0.5], [t, 1.]] {
            let a = prepare(&spike, range, true);
            assert!(gap(&a, &b) >= 4.);
            assert!(gap(&b, &a) >= 4.);
        }
    }

    #[test]
    fn unequal_pieces_of_a_reversed_traversal_match_without_repreparing() {
        let edge = NurbsCurve::new(2, vec![0., 0., 1., 1.], vec![[0.; 3], [4.; 3]], None).unwrap();
        let side = NurbsCurve::new(
            2,
            vec![0., 0., 0.75, 1., 1.],
            vec![[5.; 3], [2.; 3], [-1.; 3]],
            None,
        )
        .unwrap();
        let a = prepare(&edge, edge.domain(), false);
        let b = prepare(&side, side.domain(), true);
        let mut left = EnclosureScratch::new(2).unwrap();
        let mut right = EnclosureScratch::new(2).unwrap();
        let mut query = |r| {
            a.traversal_gap_upper(&b, r, [&mut left, &mut right], || true)
                .unwrap()
        };
        // Half of the edge finishes at one quarter of the reversed side.
        let split = 0.25;
        assert!(query([[0., 0.5], [1. / 12., split]]) < 1e-12);
        assert!(query([[0.5, 1.], [split, 0.75]]) < 1e-12);
        assert!(query([[0., 1.], [1. / 12., 0.75]]) > 1.);
        assert!(query([[0., 1.], [split, split]]) >= 3.);
    }

    #[test]
    fn a_fraction_query_visits_interior_knots_in_traversal_order() {
        let spike = NurbsCurve::new(
            2,
            vec![2., 2., 3., 4., 6., 6.],
            vec![[0.; 3], [0., 4., 0.], [0.; 3], [0.; 3]],
            None,
        )
        .unwrap();
        let zero = NurbsCurve::new(2, vec![0., 0., 1., 1.], vec![[0.; 3]; 2], None).unwrap();
        let a = prepare(&spike, spike.domain(), true);
        let b = prepare(&zero, zero.domain(), false);
        let mut left = EnclosureScratch::new(2).unwrap();
        let mut right = EnclosureScratch::new(2).unwrap();
        let mut query = |r| {
            a.traversal_gap_upper(&b, [r; 2], [&mut left, &mut right], || true)
                .unwrap()
        };
        assert!(query([0.1, 0.4]) < 1e-12);
        assert!(query([0.6, 0.9]) >= 4.);
        assert!(query([0.75, 0.75]) >= 4.);
    }

    #[test]
    fn subdivision_tightens_a_bound_without_repreparing_the_curves() {
        let arch = NurbsCurve::new(
            3,
            vec![0., 0., 0., 1., 1., 1.],
            vec![[0.; 3], [0., 2., 0.], [0.; 3]],
            None,
        )
        .unwrap();
        let zero = NurbsCurve::new(2, vec![0., 0., 1., 1.], vec![[0.; 3]; 2], None).unwrap();
        let a = prepare(&arch, arch.domain(), true);
        let b = prepare(&zero, zero.domain(), false);
        let mut left = EnclosureScratch::new(3).unwrap();
        let mut right = EnclosureScratch::new(2).unwrap();
        let mut query = |r| a.traversal_gap_upper(&b, [r; 2], [&mut left, &mut right], || true);
        assert!(query([0., 1.]).unwrap() > 1.3);
        for r in [[0., 0.5], [0.5, 1.], [0.5, 0.5]] {
            assert!((1.0..1.000000001).contains(&query(r).unwrap()));
        }
        assert!(query([0., 0.25]).unwrap() < 0.751);
        for r in [[0.2, 0.1], [-0.1, 0.5], [0., f64::NAN], [0., 1.1]] {
            assert_eq!(query(r), Err(Error::InvalidInput));
        }
    }

    #[test]
    fn no_partial_bound_on_scratch_or_work_exhaustion() {
        let c = NurbsCurve::new(2, vec![0., 0., 1., 1.], vec![[0.; 3], [1.; 3]], None).unwrap();
        let a = prepare(&c, [0.25, 0.75], false);
        let mut left = EnclosureScratch::new(2).unwrap();
        let mut right = EnclosureScratch::new(2).unwrap();
        let mut small = EnclosureScratch::new(1).unwrap();
        assert_eq!(
            a.traversal_gap_upper(&a, [[0., 1.]; 2], [&mut left, &mut small], || true),
            Err(Error::Capacity)
        );
        let mut work = 0;
        a.traversal_gap_upper(&a, [[0., 1.]; 2], [&mut left, &mut right], || {
            work += 1;
            true
        })
        .unwrap();
        for mut remaining in 0..work {
            assert_eq!(
                a.traversal_gap_upper(&a, [[0., 1.]; 2], [&mut left, &mut right], || {
                    remaining -= 1;
                    remaining >= 0
                }),
                Err(Error::WorkLimit)
            );
        }
    }
}
