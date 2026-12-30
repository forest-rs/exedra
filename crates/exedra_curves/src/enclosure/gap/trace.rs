// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! A spline traversal against a straight path in a tensor-product chart.

use super::*;
use crate::{NurbsSurface, enclosure::surface::pieces};

// Progress along the UV segment while one coordinate visits a knot span.
fn progress([a, b]: [f64; 2], p: I) -> Result<Span, Error> {
    let (start, end) = if a < b {
        (alpha(I::p(p.lo), a, b)?, alpha(I::p(p.hi), a, b)?)
    } else if b < a {
        (
            reflect(alpha(I::p(p.hi), b, a)?),
            reflect(alpha(I::p(p.lo), b, a)?),
        )
    } else {
        (I::ZERO, I::ONE)
    };
    Ok(Span { start, end })
}

fn clip([a, b]: [f64; 2], p: I, range: [I; 2]) -> Result<[I; 2], Error> {
    let [x, y] = range.map(|t| {
        let v = checked(I::p(a).lerp(I::p(b), t))?;
        Ok(I {
            lo: v.lo.clamp(p.lo, p.hi),
            hi: v.hi.clamp(p.lo, p.hi),
        })
    });
    Ok([x?, y?])
}

// On the diagonal both Bernstein bases use the same parameter. Gather
// terms with i+j=k in homogeneous coordinates. As in restrict_span we
// retain the binomial factor in each weight for difference().
fn diagonal(
    scratch: &mut EnclosureScratch,
    [m, n]: [u32; 2],
    admit: &mut impl FnMut() -> bool,
) -> Result<usize, Error> {
    let count = m as usize + n as usize - 1;
    for c in &mut scratch.left[..count] {
        charge(admit)?;
        c.point = [I::ZERO; 3];
        c.weight = I::ZERO;
    }
    let mut u = I::ONE;
    for i in 0..m {
        u = next_binomial(u, m - 1, i)?;
        let mut v = I::ONE;
        for j in 0..n {
            charge(admit)?;
            v = next_binomial(v, n - 1, j)?;
            let p = scratch.right[i as usize * n as usize + j as usize];
            let c = &mut scratch.left[i as usize + j as usize];
            let w = u * v * p.weight;
            c.weight = c.weight + w;
            for (x, y) in c.point.iter_mut().zip(p.point) {
                *x = *x + w * y;
            }
        }
    }
    for c in &mut scratch.left[..count] {
        charge(admit)?;
        if checked(c.weight)?.lo <= 0. {
            return Err(Error::NumericLimit);
        }
        for x in &mut c.point {
            *x = checked(*x / c.weight)?;
        }
    }
    Ok(count)
}

impl PreparedNurbsEnclosure<'_, 3> {
    /// Bound the distance from a spline traversal to a surface along a UV segment.
    ///
    /// The two traversal fractions correspond to the two UV endpoints in
    /// knot coordinates. Both interpolate linearly in a shared parameter.
    /// Either coordinate may decrease or stay fixed. At discontinuities
    /// both limiting values may contribute. The bound covers the entire
    /// path, including between knots. A large bound is inconclusive.
    ///
    /// Supply scratch for the curve order and the product of the two
    /// surface orders, respectively. No allocation is required. Admission
    /// precedes span lookups, visits, control loads, blends and products.
    ///
    /// # Errors
    /// Returns an error for invalid or decreasing fractions, out-of-domain
    /// coordinates, insufficient scratch, exhausted work or numerical limits.
    pub fn surface_segment_gap_upper(
        &self,
        surface: &NurbsSurface,
        interval: [f64; 2],
        uv: [[f64; 2]; 2],
        scratch: [&mut EnclosureScratch; 2],
        admit: impl FnMut() -> bool,
    ) -> Result<f64, Error> {
        self.surface_segment_gap_within(surface, interval, uv, f64::INFINITY, scratch, admit)?
            .ok_or(Error::NumericLimit)
    }

    /// Try to bound the whole traversal as in [`Self::surface_segment_gap_upper`],
    /// stopping when a single span makes the requested bound unattainable.
    ///
    /// A successful `Some` contains the same upper bound as the full check.
    /// `None` is inconclusive. It gives no distance estimate for the path or
    /// evidence of a mismatch. A caller can subdivide and check both halves.
    /// A nonnegative infinite limit requests the full check.
    ///
    /// # Errors
    /// Rejects negative and NaN limits. Other errors are as for
    /// [`Self::surface_segment_gap_upper`] on the work actually visited.
    pub fn surface_segment_gap_within(
        &self,
        surface: &NurbsSurface,
        interval: [f64; 2],
        uv: [[f64; 2]; 2],
        limit: f64,
        scratch: [&mut EnclosureScratch; 2],
        mut admit: impl FnMut() -> bool,
    ) -> Result<Option<f64>, Error> {
        if limit.is_nan() || limit < 0. {
            return Err(Error::InvalidInput);
        }
        let query = fractions(interval)?;
        for p in uv {
            for (x, [a, b]) in p.into_iter().zip(surface.domain()) {
                if !(a <= x && x <= b) {
                    return Err(Error::InvalidInput);
                }
            }
        }
        let [curve, patch] = scratch;
        let [nu, nv] = surface.orders().map(|o| o as usize);
        if curve.row.len() < self.order()
            || patch.row.len() < nu.checked_mul(nv).ok_or(Error::Capacity)?
        {
            return Err(Error::Capacity);
        }
        let [ku, kv] = surface.knots();
        let [us, vs] = [0, 1].map(|i| uv.map(|p| p[i]));
        let hull = |[a, b]: [f64; 2]| [a.min(b), a.max(b)];
        charge(&mut admit)?;
        let spans = self.active(query)?;
        charge(&mut admit)?;
        let rows = pieces(kv, nv, hull(vs));
        charge(&mut admit)?;
        let mut maximum: Option<f64> = None;
        for u in pieces(ku, nu, hull(us)) {
            charge(&mut admit)?;
            let s = progress(us, u.parameter)?;
            for v in rows.clone() {
                charge(&mut admit)?;
                let [start, end] = s.overlap(progress(vs, v.parameter)?);
                if start.lo > end.hi {
                    continue;
                }
                for index in spans.clone() {
                    charge(&mut admit)?;
                    let range = Span { start, end }.overlap(self.span_fraction(index, query)?);
                    if range[0].lo > range[1].hi {
                        continue;
                    }
                    let ends = [clip(us, u.parameter, range)?, clip(vs, v.parameter, range)?];
                    surface.bezier_patch([u, v], ends, patch, &mut admit)?;
                    let n = diagonal(patch, surface.orders(), &mut admit)?;
                    self.restrict_span(index, stretch(range, query)?, curve, &mut admit)?;
                    let gap = difference(&curve.row[..self.order()], &patch.left[..n], &mut admit)?;
                    if gap > limit {
                        return Ok(None);
                    }
                    maximum = Some(gap.max(maximum.unwrap_or(0.)));
                }
            }
        }
        Ok(Some(maximum.ok_or(Error::NumericLimit)?))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{NurbsCurve, enclosure::gap::tests::prepare};
    use alloc::vec;

    #[test]
    fn rational_diagonal_checks_the_interior_and_direction() {
        let knots = vec![0., 0., 1., 1.];
        let surface = NurbsSurface::new(
            [2, 2],
            [knots.clone(), knots.clone()],
            vec![[0.; 3], [0., 1., 0.], [1., 0., 0.], [1.; 3]],
            Some(vec![1., 2., 2., 3.]),
        )
        .unwrap();
        let curve = NurbsCurve::new(
            3,
            vec![0., 0., 0., 1., 1., 1.],
            vec![[0.; 3], [0.5, 0.5, 0.], [1.; 3]],
            Some(vec![1., 2., 3.]),
        )
        .unwrap();
        let chord = NurbsCurve::new(2, knots, vec![[0.; 3], [1.; 3]], None).unwrap();
        let mut a = EnclosureScratch::new(3).unwrap();
        let mut b = EnclosureScratch::new(4).unwrap();
        let mut check = |c: &NurbsCurve, uv| {
            prepare(c, c.domain(), true)
                .surface_segment_gap_upper(&surface, [0., 1.], uv, [&mut a, &mut b], || true)
                .unwrap()
        };
        assert!(check(&curve, [[1.; 2], [0.; 2]]) < 1e-12);
        assert!(check(&curve, [[0.; 2], [1.; 2]]) >= 1.);
        assert!(check(&chord, [[1.; 2], [0.; 2]]) >= 0.125);
    }

    #[test]
    fn an_inconclusive_first_span_can_stop_the_gap_check() {
        let knots = vec![0., 0., 1., 1.];
        let surface = NurbsSurface::new(
            [2, 2],
            [knots.clone(), knots],
            vec![[0.; 3], [0., 1., 0.], [1., 0., 0.], [1., 1., 0.]],
            None,
        )
        .unwrap();
        // The maximum is on the last span. Returning the first span's
        // upper bound as a bound on the entire edge would be unsound.
        let curve = NurbsCurve::new(
            2,
            vec![0., 0., 0.5, 1., 1.],
            vec![[0., 0., 1.], [0.5, 0., 1.], [1., 0., 3.]],
            None,
        )
        .unwrap();
        let edge = prepare(&curve, curve.domain(), false);
        let mut a = EnclosureScratch::new(2).unwrap();
        let mut b = EnclosureScratch::new(4).unwrap();
        let mut check = |limit, budget| {
            let mut work = 0;
            let outcome = edge.surface_segment_gap_within(
                &surface,
                [0., 1.],
                [[0., 0.], [1., 0.]],
                limit,
                [&mut a, &mut b],
                || {
                    work += 1;
                    work <= budget
                },
            );
            (outcome, work)
        };
        let (full, total) = check(f64::INFINITY, 10000);
        let gap = full.unwrap().unwrap();
        assert!(gap >= 3.);
        assert_eq!(check(gap, total).0, Ok(Some(gap)));
        let (early, used) = check(0.5, total);
        assert_eq!(early, Ok(None));
        assert!(used < total);
        assert_eq!(check(2., used).0, Err(Error::WorkLimit));
        assert_eq!(check(2., total).0, Ok(None));
        for bad in [-1., f64::NAN] {
            assert_eq!(check(bad, 0), (Err(Error::InvalidInput), 0));
        }
    }

    #[test]
    fn independent_knot_cuts_and_stationary_coordinates() {
        let surface = NurbsSurface::new(
            [2, 2],
            [vec![0., 0., 0.25, 1., 1.], vec![0., 0., 0.6, 1., 1.]],
            [0., 0.25, 1.]
                .into_iter()
                .flat_map(|x| [0., 0.6, 1.].map(|y| [x, y, 0.]))
                .collect(),
            None,
        )
        .unwrap();
        for (x, y) in [(1., 0.), (0., 1.), (1., 0.6)] {
            let curve = NurbsCurve::new(
                2,
                vec![0., 0., 0.5, 1., 1.],
                vec![[0., 0.6, 0.], [x * 0.5, (0.6 + y) * 0.5, 0.], [x, y, 0.]],
                None,
            )
            .unwrap();
            let edge = prepare(&curve, curve.domain(), false);
            let mut a = EnclosureScratch::new(2).unwrap();
            let uv = [[x * 0.125, 0.6 + (y - 0.6) * 0.125], [x, y]];
            let mut check = |capacity, mut limit: usize| {
                let mut b = EnclosureScratch::new(capacity).unwrap();
                edge.surface_segment_gap_upper(&surface, [0.125, 1.], uv, [&mut a, &mut b], || {
                    limit = limit.saturating_sub(1);
                    limit > 0
                })
            };
            assert!(check(4, 10000).unwrap() < 1e-12);
            assert_eq!(check(3, 10000), Err(Error::Capacity));
            assert_eq!(check(4, 30), Err(Error::WorkLimit));
        }
    }
}
