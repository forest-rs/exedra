// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Bound the original tensor product directly in source knot coordinates.

use super::{
    EnclosureError as Error, EnclosureScratch, I, PointEnclosure, RationalControl, alpha, checked,
    rational_blend,
};
use crate::{NurbsSurface, nurbs::span_at};

pub(super) mod regularity;
mod triangles;

type Control = RationalControl<3>;

/// One nonempty knot span restricted to the requested closed interval.
#[derive(Clone, Copy)]
pub(super) struct Piece<'a> {
    knots: &'a [f64],
    index: usize,
    pub(super) parameter: I,
}

pub(super) fn pieces(
    knots: &[f64],
    order: usize,
    [lo, hi]: [f64; 2],
) -> impl Iterator<Item = Piece<'_>> + Clone {
    let first = span_at(knots, order, lo);
    let last = span_at(knots, order, hi);
    (first..=last).filter_map(move |index| {
        let (a, b) = (knots[index], knots[index + 1]);
        (a < b).then_some(Piece {
            knots,
            index,
            parameter: I {
                lo: lo.max(a),
                hi: hi.min(b),
            },
        })
    })
}

impl Piece<'_> {
    fn reduce(self, d: &mut [Control], admit: &mut impl FnMut() -> bool) -> Result<Control, Error> {
        for r in 1..d.len() {
            self.reduce_level(d, r, self.parameter, admit)?;
        }
        Ok(d[d.len() - 1])
    }

    fn reduce_level(
        self,
        d: &mut [Control],
        r: usize,
        parameter: I,
        admit: &mut impl FnMut() -> bool,
    ) -> Result<(), Error> {
        self.reduce_from(None, d, r, parameter, admit)
    }

    // The first level of a separate branch can read the shared prefix
    // directly. Later levels reduce the scratch row in place.
    fn reduce_from(
        self,
        prefix: Option<&[Control]>,
        d: &mut [Control],
        r: usize,
        parameter: I,
        admit: &mut impl FnMut() -> bool,
    ) -> Result<(), Error> {
        let n = d.len();
        for j in (r..n).rev() {
            let src = prefix.unwrap_or(d);
            let (a, b) = (src[j - 1], src[j]);
            let t = alpha(
                parameter,
                self.knots[j + self.index + 1 - n],
                self.knots[j + self.index + 1 - r],
            )?;
            let weights = a.weight.union(b.weight);
            if !admit() {
                return Err(Error::WorkLimit);
            }
            if t.lo == t.hi {
                d[j] = rational_blend(a, b, t, weights)?;
                continue;
            }
            let (weight, beta) = if weights.lo == weights.hi {
                (weights, t)
            } else {
                if !admit() {
                    return Err(Error::WorkLimit);
                }
                // Keep both endpoint charges even with a single coordinate blend.
                let beta = rational_fraction(t, a.weight, b.weight);
                let weight = checked(a.weight.lerp(b.weight, t))?
                    .intersect(weights)
                    .ok_or(Error::NumericLimit)?;
                (weight, beta)
            };
            let mut point = [I::ZERO; 3];
            for (k, p) in point.iter_mut().enumerate() {
                *p = checked(span_blend(a.point[k], b.point[k], beta))?;
            }
            d[j] = Control { point, weight };
        }
        Ok(())
    }
}

// Coordinate hull for a span of a surface. Both controls have already
// been validated and the weight fraction is constrained to [0, 1].
// Use a single forward error bound here. Keep the tighter per-operation
// rounding of I::lerp for weights, where error feeds the next ratio.
fn span_blend(a: I, b: I, t: I) -> I {
    debug_assert!(
        a.valid() && b.valid() && t.valid() && I::UNIT.contains(t),
        "surface reduction requires finite controls and a convex fraction"
    );
    #[inline(always)]
    fn lower(a: f64, b: f64, t: I) -> f64 {
        // Increasing in both controls, affine in the fraction.
        let t = if a <= b { t.lo } else { t.hi };
        if t == 0. {
            return a;
        }
        if t == 1. {
            return b;
        }
        let x = (1. - t) * a;
        let y = t * b;
        let sum = x + y;
        if !sum.is_finite() {
            return a.min(b);
        }
        // Let u = 2^-53, h be the smallest subnormal, M = max(|x|,|y|).
        // Each finite rounding costs <= u*|exact| + h/2. The complement
        // is normal. In terms of the rounded products, the two products
        // (including 1-t), sum and final subtraction together cost
        // <= (2+1+2+2)*u*M/(1-u)^8 + 4*h, even under cancellation.
        // The allowance 8*u*M + 8*h still covers this after rounding
        // the allowance itself. The convex hull gives a second bound.
        let error = x.abs().max(y.abs()) * (4. * f64::EPSILON) + 8. * f64::from_bits(1);
        (sum - error).max(a.min(b))
    }
    I {
        lo: lower(a.lo, b.lo, t),
        hi: -lower(-a.hi, -b.hi, t),
    }
}

// For positive weights the fraction t*b / ((1-t)*a + t*b) grows
// with t and b and decreases with a. Write it as y/(x+y). Since
// this increases with y, use the SAME bound on y in both places.
// This avoids treating the numerator and denominator as independent.
// Validated weights lie in [2^-256, 2^256], so sums stay finite.
fn rational_fraction(t: I, a: I, b: I) -> I {
    let lo = (t.lo * b.lo).next_down().max(0.);
    let hi = (t.hi * b.hi).next_up();
    let x = ((1. - t.lo).next_up() * a.hi).next_up();
    let y = ((1. - t.hi).next_down().max(0.) * a.lo).next_down().max(0.);
    I {
        lo: (lo / (lo + x).next_up()).next_down().max(0.),
        hi: (hi / (hi + y).next_down()).next_up().min(1.),
    }
}

struct Entry<'a> {
    net: &'a NurbsSurface,
    first: usize,
    v: I,
    result: Control,
    cost: u64,
}

// Neighboring rectangles often have the same V range even when their
// U ranges differ. A row begins at a unique flat control offset for
// each (U control, V span) in a given net. Keep the full key on a hit.
const SLOTS: usize = 256;
fn slot(first: usize, v: I) -> usize {
    // Mix the mantissa as well as the exponent for adjacent dyadic cuts.
    let bits = v.lo.to_bits().wrapping_add(v.hi.to_bits().rotate_left(19));
    let high = bits.wrapping_mul(0x9e37_79b9_7f4a_7c15).to_be_bytes()[0];
    (usize::from(high) ^ first.wrapping_mul(31)) & (SLOTS - 1)
}

/// Bounded reuse of control rows across surface enclosure queries.
///
/// Create with [`Default::default`]. The first call reserves space for
/// 256 rows. Further queries can mix borrowed surfaces without growing
/// the cache. A collision only discards work that could have been reused.
/// Hit order affects neither the returned bounds nor the work charge.
#[derive(Default)]
pub struct SurfaceEnclosureCache<'a> {
    rows: alloc::vec::Vec<Option<Entry<'a>>>,
}

impl core::fmt::Debug for SurfaceEnclosureCache<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("SurfaceEnclosureCache")
            .field("capacity_bytes", &self.capacity_bytes())
            .finish_non_exhaustive()
    }
}

impl<'a> SurfaceEnclosureCache<'a> {
    /// Bytes retained for entries, excluding allocator overhead and
    /// the borrowed control nets.
    #[must_use]
    pub fn capacity_bytes(&self) -> usize {
        self.rows.capacity() * size_of::<Option<Entry<'a>>>()
    }

    /// Like [`NurbsSurface::enclose`], retaining intermediate V reductions
    /// for repeated queries. Each hit repeats all original admission calls.
    ///
    /// # Errors
    /// Returns the same input, numeric, capacity and work errors as
    /// [`NurbsSurface::enclose`]. No partial row is stored.
    pub fn enclose(
        &mut self,
        net: &'a NurbsSurface,
        range: [[f64; 2]; 2],
        scratch: &mut EnclosureScratch,
        admit: impl FnMut() -> bool,
    ) -> Result<PointEnclosure, Error> {
        if self.rows.is_empty() {
            self.rows.resize_with(SLOTS, || None);
        }
        net.enclose_inner(range, scratch, admit, &mut self.rows)
    }
}

impl NurbsSurface {
    /// Enclose the exact surface over a closed rectangle of knot parameters
    /// `[[u_min,u_max], [v_min,v_max]]`. Either interval may be a point.
    /// Knot limits follow [`Self::evaluate`]. A rectangle that crosses a
    /// jump includes both sides.
    ///
    /// Uses the original controls, including when one parameter is fixed.
    /// No curve extraction or allocation is needed. Size `scratch` for the
    /// larger order. Admission precedes each control load and rational blend.
    /// Bounds need not be tight. Subdivide the rectangle for tighter bounds.
    ///
    /// # Errors
    /// Returns an error for invalid or out-of-domain intervals, insufficient
    /// scratch, rejected work or unresolved arithmetic. No partial box is returned.
    pub fn enclose(
        &self,
        range: [[f64; 2]; 2],
        scratch: &mut EnclosureScratch,
        admit: impl FnMut() -> bool,
    ) -> Result<PointEnclosure, Error> {
        self.enclose_inner(range, scratch, admit, &mut [])
    }

    fn enclose_inner<'a>(
        &'a self,
        range: [[f64; 2]; 2],
        scratch: &mut EnclosureScratch,
        mut admit: impl FnMut() -> bool,
        cache: &mut [Option<Entry<'a>>],
    ) -> Result<PointEnclosure, Error> {
        for ([lo, hi], [a, b]) in range.into_iter().zip(self.domain()) {
            if !(a <= lo && lo <= hi && hi <= b) {
                return Err(Error::InvalidInput);
            }
        }
        let [nu, nv] = self.orders().map(|n| n as usize);
        if scratch.row.len() < nu.max(nv) {
            return Err(Error::Capacity);
        }
        let [ku, kv] = self.knots();
        let stride = self.dimensions()[1];
        let rows = &mut scratch.left[..nu];
        let row = &mut scratch.row[..nv];
        let spans_v = pieces(kv, nv, range[1]);
        let mut bounds: Option<[I; 3]> = None;
        for u in pieces(ku, nu, range[0]) {
            for v in spans_v.clone() {
                for (i, out) in rows.iter_mut().enumerate() {
                    let start = (u.index + 1 - nu + i) * stride + (v.index + 1 - nv);
                    let entry = cache.get_mut(slot(start, v.parameter));
                    if let Some(Some(e)) = entry.as_deref()
                        && core::ptr::eq(e.net, self)
                        && e.first == start
                        && e.v.lo == v.parameter.lo
                        && e.v.hi == v.parameter.hi
                    {
                        for _ in 0..e.cost {
                            if !admit() {
                                return Err(Error::WorkLimit);
                            }
                        }
                        *out = e.result;
                        continue;
                    }
                    for (j, slot) in row.iter_mut().enumerate() {
                        if !admit() {
                            return Err(Error::WorkLimit);
                        }
                        *slot = Control {
                            point: self.points()[start + j].map(I::p),
                            weight: I::p(self.weights().map_or(1., |w| w[start + j])),
                        };
                    }
                    let mut cost = nv as u64;
                    *out = v.reduce(row, &mut || {
                        cost += 1;
                        admit()
                    })?;
                    if let Some(slot) = entry {
                        *slot = Some(Entry {
                            net: self,
                            first: start,
                            v: v.parameter,
                            result: *out,
                            cost,
                        });
                    }
                }
                let point = u.reduce(rows, &mut admit)?.point;
                bounds = Some(bounds.map_or(point, |prev| {
                    core::array::from_fn(|i| prev[i].union(point[i]))
                }));
            }
        }
        Ok(PointEnclosure {
            coordinates: bounds.ok_or(Error::InvalidInput)?,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use alloc::vec;

    #[test]
    fn cached_rows_keep_their_source_span_and_admission_cost() {
        let make = |z| {
            NurbsSurface::new(
                [2, 2],
                [vec![0., 0., 1., 1.], vec![0., 0., 1., 1., 2., 2.]],
                [0., 1.]
                    .into_iter()
                    .flat_map(|x| [0., 1., 5., 6.].map(|y| [x, y, z]))
                    .collect(),
                Some(vec![1., 2., 3., 4., 2., 3., 4., 5.]),
            )
            .unwrap()
        };
        let a = make(0.);
        let b = make(2.);
        let mut cache = SurfaceEnclosureCache::default();
        let mut scratch = EnclosureScratch::new(2).unwrap();
        assert_eq!(cache.capacity_bytes(), 0);
        for net in [&a, &a, &b, &a] {
            for v in [[0.25, 0.75], [0.25, 1.], [1., 1.], [0., 2.]] {
                for u in [[0., 1.], [0.25, 0.5]] {
                    let mut expected = 0;
                    let bounds = net
                        .enclose([u, v], &mut scratch, || {
                            expected += 1;
                            true
                        })
                        .unwrap()
                        .bounds();
                    let mut actual = 0;
                    let cached = cache
                        .enclose(net, [u, v], &mut scratch, || {
                            actual += 1;
                            true
                        })
                        .unwrap();
                    assert_eq!((cached.bounds(), actual), (bounds, expected));
                    let mut remaining = expected - 1;
                    assert!(matches!(
                        cache.enclose(net, [u, v], &mut scratch, || {
                            remaining -= 1;
                            remaining >= 0
                        }),
                        Err(Error::WorkLimit)
                    ));
                }
            }
        }
        assert!(cache.capacity_bytes() > 0);
    }

    #[test]
    fn span_blends_cover_cancellation_and_gradual_underflow() {
        let tiny = f64::from_bits(1);
        for scale in [tiny, f64::MIN_POSITIVE, 1., 1e200, f64::MAX] {
            let a = I::p(-scale);
            let b = I::p(scale);
            for (x, y) in [(a, b), (b, a)] {
                let half = span_blend(x, y, I::p(0.5));
                assert!(half.valid() && half.contains(I::ZERO));
                let middle = span_blend(x, y, I { lo: 0.25, hi: 0.75 });
                let radius = if scale == tiny { tiny } else { scale * 0.5 };
                assert!(
                    middle.valid()
                        && middle.contains(I {
                            lo: -radius,
                            hi: radius
                        })
                );
                assert!(a.union(b).contains(middle));
            }
        }
        // At this fraction 1 - t rounds to one. The exact result
        // 1 - 2^-54 lies between one and its predecessor.
        let near = span_blend(I::ONE, I::ZERO, I::p(f64::EPSILON * 0.25));
        assert!(near.lo < 1. && near.hi == 1.);
    }

    #[test]
    fn rational_fractions_keep_each_weight_on_both_sides_of_the_ratio() {
        let t = I { lo: 0.25, hi: 0.5 };
        let f = rational_fraction(t, I { lo: 1., hi: 2. }, I { lo: 2., hi: 4. });
        assert!(f.lo <= 0.25 && f.lo > 0.24999);
        assert!(f.hi >= 0.8 && f.hi < 0.80001);
        let tiny = I::p(f64::from_bits(1));
        let small = I::p(2.0_f64.powi(-256));
        let large = I::p(2.0_f64.powi(256));
        let near_zero = rational_fraction(tiny, large, small);
        assert!(near_zero.valid() && near_zero.lo == 0. && near_zero.hi > 0.);
        let whole = rational_fraction(I::UNIT, small, large);
        assert_eq!([whole.lo, whole.hi], [0., 1.]);
    }

    #[test]
    fn a_point_uses_its_own_side_of_a_break_and_a_box_visits_both() {
        let s = NurbsSurface::new(
            [2, 2],
            [vec![0., 0., 1., 1., 2., 2.], vec![0., 0., 1., 1.]],
            [0., 1., 5., 6.]
                .into_iter()
                .flat_map(|x| [[x, 0., 0.], [x, 1., 1.]])
                .collect(),
            None,
        )
        .unwrap();
        let mut scratch = EnclosureScratch::new(2).unwrap();
        let query = [[1., 1.], [0., 0.]];
        let b = s.enclose(query, &mut scratch, || true).unwrap().bounds();
        assert_eq!(b, [[5., 0., 0.]; 2]);
        let [lo, hi] = s
            .enclose([[0.5, 1.], [0., 0.]], &mut scratch, || true)
            .unwrap()
            .bounds();
        assert!(lo[0] <= 0.5 && hi[0] >= 5.);
        assert!(matches!(
            s.enclose(query, &mut EnclosureScratch::new(1).unwrap(), || true),
            Err(Error::Capacity)
        ));
        assert!(matches!(
            s.enclose([[1., 0.], [0., 1.]], &mut scratch, || true),
            Err(Error::InvalidInput)
        ));
    }

    #[test]
    fn a_common_weight_cancels_without_division() {
        let bounds = |weights| {
            let surface = NurbsSurface::new(
                [2, 2],
                [vec![0., 0., 1., 1.], vec![0., 0., 1., 1.]],
                vec![[0.; 3], [2.; 3], [4.; 3], [6.; 3]],
                weights,
            )
            .unwrap();
            surface
                .enclose(
                    [[0.25, 0.75]; 2],
                    &mut EnclosureScratch::new(2).unwrap(),
                    || true,
                )
                .unwrap()
                .bounds()
        };
        let expected = bounds(None);
        assert!(expected[0][0] <= 1.5 && expected[1][0] >= 4.5);
        for weight in [1e-75, 3., 1e75] {
            assert_eq!(bounds(Some(vec![weight; 4])), expected);
        }
    }

    #[test]
    fn positive_weights_keep_rational_interior_extrema_inside_the_box() {
        let s = NurbsSurface::new(
            [3, 2],
            [vec![0., 0., 0., 1., 1., 1.], vec![0., 0., 1., 1.]],
            [0., 5., 0.]
                .into_iter()
                .flat_map(|z| [[100000., 0., z], [100000., 2., z]])
                .collect(),
            Some(vec![1., 1., 2., 2., 1., 1.]),
        )
        .unwrap();
        let mut scratch = EnclosureScratch::new(3).unwrap();
        let query = [[0.25, 0.75], [0.1, 0.9]];
        let mut work = 0;
        let [lo, hi] = s
            .enclose(query, &mut scratch, || {
                work += 1;
                true
            })
            .unwrap()
            .bounds();
        assert!(lo[2] <= 30. / 11. && hi[2] >= 10. / 3.);
        assert!(lo[1] <= 0.2 && hi[1] >= 1.8);
        assert_eq!(lo[0], hi[0]);
        let mut left = work - 1;
        assert!(matches!(
            s.enclose(query, &mut scratch, || {
                left -= 1;
                left >= 0
            }),
            Err(Error::WorkLimit)
        ));
        let [lo, hi] = s
            .enclose([[0.5; 2]; 2], &mut scratch, || true)
            .unwrap()
            .bounds();
        assert!(lo[2] <= 10. / 3. && hi[2] >= 10. / 3. && hi[2] - lo[2] < 1e-12);
    }
}
