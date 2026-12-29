// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Axial rise per radian on an ordered angular projection.

use super::{
    EnclosureError as Error, EnclosureScratch, I, PreparedNurbsEnclosure, RationalControl, checked,
    next_binomial, projected,
};
use exedra_math::Placement3;

impl PreparedNurbsEnclosure<'_, 3> {
    /// Enclose axial height change per radian of unwrapped polar angle.
    ///
    /// Use the frame's XY axes for the angle and its Z axis for height.
    /// The interval contains every secant slope on the traversal, including
    /// across knots. Reversing traversal leaves the slopes unchanged.
    /// No constant radius or particular surface is assumed.
    ///
    /// Returns `Ok(None)` if angular order, continuity or a finite slope
    /// cannot be established. Uses one scratch row of curve order and
    /// quadratic work per active span. No allocation is required.
    ///
    /// # Errors
    /// Rejects nonfinite frames, insufficient scratch, arithmetic limits
    /// or exhausted admission. Every control and product is metered.
    pub fn axial_slope_bounds(
        &self,
        frame: Placement3,
        scratch: &mut EnclosureScratch,
        mut admit: impl FnMut() -> bool,
    ) -> Result<Option<[f64; 2]>, Error> {
        if !frame.rows.iter().flatten().all(|x| x.is_finite()) {
            return Err(Error::InvalidInput);
        }
        let mut bounds: Option<I> = None;
        let mut sense = None;
        let knots = self.source.curve().knots;
        let mut previous = None;
        let mut resolved = true;
        self.visit_spans([0., 1.], scratch, None, &mut admit, |k, s, admit| {
            // Include jumps at either closed endpoint even when only
            // one side contributes to the derivative.
            if previous.is_some_and(|j| k - j >= self.order()) {
                resolved = false;
            }
            previous = Some(k);
            if !resolved || knots[k + 1] <= self.range[0] || knots[k] >= self.range[1] {
                return Ok(());
            }
            if let Some(slope) = span(&mut s.row[..self.order()], frame, &mut sense, admit)? {
                bounds = Some(bounds.map_or(slope, |old| old.union(slope)));
            } else {
                resolved = false;
            }
            Ok(())
        })?;
        Ok(bounds.filter(|_| resolved).map(|i| [i.lo, i.hi]))
    }
}

// With homogeneous coordinates X,Y,Z,W the slope factors into
// (X²+Y²)/W² times (W Z' - Z W')/(X Y' - Y X'). Bound the two ratios
// separately. Keeping the dot and determinant products in Bernstein
// form avoids losing a whole span of angular travel to an XY box.
fn span(
    row: &mut [RationalControl<3>],
    frame: Placement3,
    sense: &mut Option<bool>,
    admit: &mut impl FnMut() -> bool,
) -> Result<Option<I>, Error> {
    let degree = u32::try_from(row.len() - 1).map_err(|_| Error::Capacity)?;
    let mut binomial = I::ONE;
    for (i, c) in (0..=degree).zip(row.iter_mut()) {
        if !admit() {
            return Err(Error::WorkLimit);
        }
        let axis =
            |j: usize| projected(c.point, frame.rows.map(|r| r[3]), frame.rows.map(|r| r[j]));
        c.point = [axis(0)?, axis(1)?, axis(2)?];
        binomial = next_binomial(binomial, degree, i)?;
        c.weight = checked(c.weight * binomial)?;
    }
    let last = row.len() - 1;
    let mut radius = None;
    let mut rate = None;
    let include = |out: &mut Option<I>, x: I| *out = Some(out.map_or(x, |y| y.union(x)));
    for k in 0..=2 * last {
        let [mut dot, mut weight, mut rise, mut turn] = [I::ZERO; 4];
        for i in k.saturating_sub(last)..=k / 2 {
            if !admit() {
                return Err(Error::WorkLimit);
            }
            let j = k - i;
            let (a, b) = (row[i], row[j]);
            let w = a.weight * b.weight;
            let [x, y, z] = a.point;
            let [u, v, h] = b.point;
            let pair = if i == j { w } else { w + w };
            dot = dot + pair * (x * u + y * v);
            weight = weight + pair;
            if i < j {
                // Multiplying the two derivative polynomials by t(1-t)
                // gives the same basis products, weighted by j-i. Both
                // endpoint coefficients vanish and cancel in the ratio.
                let d = w * I::p(f64::from(
                    u32::try_from(j - i).map_err(|_| Error::Capacity)?,
                ));
                turn = turn + d * (x * v - y * u);
                rise = rise + d * (h - z);
            }
        }
        if checked(weight)?.lo <= 0. {
            return Ok(None);
        }
        include(&mut radius, checked(dot / weight)?);
        if k != 0 && k != 2 * last {
            let turn = checked(turn)?;
            let positive = turn.lo > 0.;
            if (!positive && turn.hi >= 0.) || *sense.get_or_insert(positive) != positive {
                return Ok(None);
            }
            include(&mut rate, checked(rise / turn)?);
        }
    }
    match (radius, rate) {
        (Some(r), Some(q)) if r.lo > 0. => Ok(Some(checked(r * q)?)),
        _ => Ok(None),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        NurbsCurve,
        enclosure::{PreparationLimits, SourceRange},
    };
    use alloc::vec;

    fn prepare(curve: &NurbsCurve, range: [f64; 2], reversed: bool) -> PreparedNurbsEnclosure<'_> {
        PreparedNurbsEnclosure::prepare(
            curve.view(),
            SourceRange {
                parameters: range,
                reversed,
            },
            PreparationLimits {
                max_work: 10000,
                max_controls: 32,
            },
        )
        .unwrap()
    }

    #[test]
    fn rational_slope_contains_secants_across_knots_and_in_either_direction() {
        let curve = NurbsCurve::new(
            3,
            vec![0., 0., 0., 1., 1., 2., 2., 2.],
            vec![
                [1., 0., 0.],
                [1., 0.5, 0.2],
                [0.6, 0.8, 0.5],
                [0.2, 1., 0.6],
                [-0.2, 1., 1.],
            ],
            Some(vec![1., 0.8, 2., 0.9, 1.]),
        )
        .unwrap();
        let mut scratch = EnclosureScratch::new(3).unwrap();
        let range = [0.125, 1.75];
        for reverse in [false, true] {
            let source = prepare(&curve, range, reverse);
            let query = |s: &mut EnclosureScratch, allowed: bool| {
                source.axial_slope_bounds(Placement3::IDENTITY, s, || allowed)
            };
            let [lo, hi] = query(&mut scratch, true).unwrap().unwrap();
            assert!(lo > 0. && hi < 3.);
            let uv = |t| {
                let [x, y, z] = curve.view().evaluate(t);
                [libm::atan2(y, x), z]
            };
            let mut a = uv(range[0]);
            for j in 1..=101 {
                let b = uv(range[0] + (range[1] - range[0]) * f64::from(j) / 101.);
                let slope = (b[1] - a[1]) / (b[0] - a[0]);
                assert!((lo..=hi).contains(&slope));
                a = b;
            }
            assert_eq!(query(&mut scratch, false), Err(Error::WorkLimit));
            assert_eq!(
                query(&mut EnclosureScratch::new(2).unwrap(), true),
                Err(Error::Capacity)
            );
        }
    }

    #[test]
    fn rejects_reversal_axis_contact_and_jump_at_closed_end() {
        let mut scratch = EnclosureScratch::new(2).unwrap();
        let unresolved = |c: &NurbsCurve, r, s: &mut EnclosureScratch| {
            prepare(c, r, false)
                .axial_slope_bounds(Placement3::IDENTITY, s, || true)
                .unwrap()
        };
        for end in [[1., 0., 2.], [0., 0., 2.]] {
            let c = NurbsCurve::new(
                2,
                vec![0., 0., 1., 2., 2.],
                vec![[1., 0., 0.], [1., 1., 1.], end],
                None,
            )
            .unwrap();
            assert_eq!(unresolved(&c, c.domain(), &mut scratch), None);
        }
        let c = NurbsCurve::new(
            2,
            vec![0., 0., 1., 1., 2., 2.],
            vec![[1., 0., 0.], [1., 1., 1.], [1., 1., 3.], [0., 1., 4.]],
            None,
        )
        .unwrap();
        for r in [c.domain(), [0., 1.], [1., 2.]] {
            assert_eq!(unresolved(&c, r, &mut scratch), None);
        }
    }
}
