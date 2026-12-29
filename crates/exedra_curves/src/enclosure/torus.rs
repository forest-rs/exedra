// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Rational Bernstein bounds for the implicit ring torus.

use super::{
    AngularDirection, EnclosureError, EnclosureScratch, I, PreparedNurbsEnclosure, RationalControl,
    checked, next_binomial, radial::local_point,
};
use exedra_math::Placement3;

/// Bounds for one connected part of a spline projected onto a ring torus.
/// Both rectangles exclude the origin. Their coordinates use the transpose
/// of the supplied frame applied to points relative to its origin.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TorusSpan {
    /// Maximum world displacement to the point with the two projected directions.
    pub gap_upper: f64,
    /// Inclusive ranges of local X and Y.
    pub azimuth: [[f64; 2]; 2],
    /// Inclusive ranges of local radial distance minus major radius, and Z.
    pub meridian: [[f64; 2]; 2],
    /// When proved, strict meridian direction in increasing source parameter
    /// and an upper bound on absolute azimuth change per meridian radian.
    /// A missing proof does not imply a reversal.
    pub meridian_graph: Option<(AngularDirection, f64)>,
}

impl PreparedNurbsEnclosure<'_, 3> {
    /// Enclose the projection of a bounded source onto a ring torus.
    ///
    /// Visits clipped spans in increasing original parameter order, even
    /// for a reversed source. A span whose directions are ambiguous or whose
    /// gap exceeds `target` is bisected once. The caller must still check
    /// the gaps against its tolerance and discard all results on error.
    /// The frame maps local torus coordinates to world space. Its stretch
    /// and reconstruction error are included in each gap.
    ///
    /// Uses scratch of order at least `2 * self.order() - 1`. No query
    /// allocation. Each blend, transform and coefficient product is metered.
    /// Work per span is quadratic in the spline order.
    ///
    /// # Errors
    /// Refuses nonfinite inputs, radii outside `major > minor > 0`, negative
    /// targets, insufficient scratch or work, arithmetic failure and spans
    /// whose direction rectangles cannot be separated from the origin.
    pub fn torus_spans(
        &self,
        frame: Placement3,
        [major, minor]: [f64; 2],
        target: f64,
        scratch: &mut EnclosureScratch<3>,
        mut admit: impl FnMut() -> bool,
        mut visit: impl FnMut(TorusSpan),
    ) -> Result<(), EnclosureError> {
        if !(major.is_finite() && major > minor && minor > 0. && target.is_finite() && target >= 0.)
            || !frame.rows.iter().flatten().all(|x| x.is_finite())
        {
            return Err(EnclosureError::InvalidInput);
        }
        let n = self.order();
        let width = n.checked_add(n - 1).ok_or(EnclosureError::Capacity)?;
        if scratch.row.len() < width {
            return Err(EnclosureError::Capacity);
        }
        if !admit() {
            return Err(EnclosureError::WorkLimit);
        }
        let rows = frame.rows.map(|row| row.map(I::p));
        // Maximum absolute row sum of A^T A bounds its largest eigenvalue.
        let mut norm = 0_f64;
        for i in 0..3 {
            let mut sum = I::ZERO;
            for j in 0..3 {
                let dot = checked(rows.iter().fold(I::ZERO, |s, r| s + r[i] * r[j]))?;
                sum = sum + I::p(dot.hi.max(-dot.lo));
            }
            norm = norm.max(checked(sum)?.hi);
        }
        let support = Support {
            rows,
            stretch: I::p(norm).sqrt(),
            major: I::p(major),
            minor: I::p(minor),
        };
        self.visit_spans([0., 1.], scratch, None, &mut admit, |_, s, admit| {
            s.left[..n].copy_from_slice(&s.row[..n]);
            if let Some(span) = support.bound(&mut s.left[..n], &mut s.right[..width], admit)?
                && span.gap_upper <= target
            {
                visit(span);
                return Ok(());
            }
            s.split(n, I::p(0.5), self.weights, admit)?;
            for half in [&mut s.left, &mut s.right] {
                visit(
                    support
                        .bound(&mut half[..n], &mut s.row[..width], admit)?
                        .ok_or(EnclosureError::NumericLimit)?,
                );
            }
            Ok(())
        })
    }
}

struct Support {
    rows: [[I; 4]; 3],
    stretch: I,
    major: I,
    minor: I,
}

impl Support {
    fn bound(
        &self,
        controls: &mut [RationalControl<3>],
        products: &mut [RationalControl<3>],
        admit: &mut impl FnMut() -> bool,
    ) -> Result<Option<TorusSpan>, EnclosureError> {
        let degree = controls.len() - 1;
        let mut error = 0_f64;
        let mut xyz = [I::ZERO; 3];
        let mut binomial = I::ONE;
        let n = u32::try_from(degree).map_err(|_| EnclosureError::Capacity)?;
        for (i, c) in (0..=n).zip(controls.iter_mut()) {
            if !admit() {
                return Err(EnclosureError::WorkLimit);
            }
            let (point, residual) = local_point(&self.rows, c.point)?;
            error = error.max(residual);
            for k in 0..3 {
                xyz[k] = if i == 0 {
                    point[k]
                } else {
                    xyz[k].union(point[k])
                };
            }
            binomial = next_binomial(binomial, n, i)?;
            c.point = point;
            c.weight = checked(c.weight * binomial)?;
        }
        // Store P = X²+Y², Q = P+Z²+(R²-r²)W², and W² in homogeneous
        // coordinates. Keep Bernstein binomials folded into both products.
        let offset = checked(self.major.square() - self.minor.square())?;
        let mut p_range = I::ZERO;
        for (k, out) in products.iter_mut().enumerate() {
            let [mut p, mut z, mut w] = [I::ZERO; 3];
            for i in k.saturating_sub(degree)..=degree.min(k) {
                if !admit() {
                    return Err(EnclosureError::WorkLimit);
                }
                let (a, b) = (controls[i], controls[k - i]);
                let factor = a.weight * b.weight;
                p = p + factor * (a.point[0] * b.point[0] + a.point[1] * b.point[1]);
                z = z + factor * a.point[2] * b.point[2];
                w = w + factor;
            }
            if checked(w)?.lo <= 0. {
                return Err(EnclosureError::NumericLimit);
            }
            out.point = [checked(p)?, checked(p + z + offset * w)?, w];
            let ratio = checked(p / w)?;
            p_range = if k == 0 { ratio } else { p_range.union(ratio) };
        }
        let [x, y, z] = xyz;
        let rho = checked(I::norm([x, y]))?
            .intersect(checked(p_range.sqrt())?)
            .ok_or(EnclosureError::NumericLimit)?;
        let radial = checked(rho - self.major)?;
        let d = checked(I::norm([radial, z]))?;
        if !(x.excludes_zero() || y.excludes_zero()) || d.lo <= 0. {
            return Ok(None);
        }
        // Positive W⁴ coefficients make the implicit residual a convex
        // combination of coefficient ratios. The degree-4n binomials cancel.
        let four_r2 = checked(I::p(4.) * self.major.square())?;
        let degree = products.len() - 1;
        let mut residual = 0_f64;
        for k in 0..=2 * degree {
            let mut numerator = I::ZERO;
            let mut denominator = I::ZERO;
            for i in k.saturating_sub(degree)..=degree.min(k) {
                if !admit() {
                    return Err(EnclosureError::WorkLimit);
                }
                let [p, q, w] = products[i].point;
                let [_, u, v] = products[k - i].point;
                numerator = numerator + (q * u - four_r2 * p * v);
                denominator = denominator + w * v;
            }
            if checked(denominator)?.lo <= 0. {
                return Err(EnclosureError::NumericLimit);
            }
            let ratio = checked(checked(numerator)? / denominator)?;
            residual = residual.max(ratio.hi).max(-ratio.lo);
        }
        // F = (d-r)(d+r)((rho+R)²+z²-r²). Moving along the tube
        // direction by |d-r| reaches the support at the same azimuth.
        let divisor = checked(
            (d + self.minor) * ((rho + self.major).square() + z.square() - self.minor.square()),
        )?;
        if divisor.lo <= 0. {
            return Err(EnclosureError::NumericLimit);
        }
        let gap = checked(I::p(error) + self.stretch * (I::p(residual) / divisor))?;
        let bounds = |i: I| [i.lo, i.hi];
        Ok(Some(TorusSpan {
            gap_upper: gap.hi,
            azimuth: [x, y].map(bounds),
            meridian: [radial, z].map(bounds),
            meridian_graph: graph(controls, xyz, rho, radial, d, admit)?,
        }))
    }
}

// In the open span the rational tangent is a positive combination of
// control differences P_j-P_i for i<j. Each such difference is a sum of
// adjacent ones. The chart differential is linear at a fixed point, so
// a common bound |du| <= L * signed_dv on those generators also holds
// along the curve. Enclose the differential over the entire span.
fn graph(
    controls: &[RationalControl<3>],
    [x, y, z]: [I; 3],
    rho: I,
    radial: I,
    d: I,
    admit: &mut impl FnMut() -> bool,
) -> Result<Option<(AngularDirection, f64)>, EnclosureError> {
    let mut direction = None;
    let mut slope = 0_f64;
    for pair in controls.windows(2) {
        if !admit() {
            return Err(EnclosureError::WorkLimit);
        }
        let [dx, dy, dz] = core::array::from_fn(|i| pair[1].point[i] - pair[0].point[i]);
        let dr = (x * dx + y * dy) / rho;
        let dv = (radial * dz - z * dr) / d.square();
        if !dv.valid() || !dv.excludes_zero() {
            return Ok(None);
        }
        let sense = if dv.lo > 0. {
            AngularDirection::Increasing
        } else {
            AngularDirection::Decreasing
        };
        if *direction.get_or_insert(sense) != sense {
            return Ok(None);
        }
        let du = (x * dy - y * dx) / rho.square();
        let ratio = du / dv;
        if !ratio.valid() {
            return Ok(None);
        }
        slope = slope.max(ratio.hi).max(-ratio.lo);
    }
    Ok(direction.map(|sense| (sense, slope)))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        NurbsCurve,
        enclosure::{PreparationLimits, SourceRange},
    };
    use alloc::vec;

    fn arc(points: [[f64; 3]; 3]) -> NurbsCurve<3> {
        NurbsCurve::new(
            3,
            vec![0., 0., 0., 1., 1., 1.],
            points.to_vec(),
            Some(vec![1., core::f64::consts::FRAC_1_SQRT_2, 1.]),
        )
        .unwrap()
    }
    fn prepare(curve: &NurbsCurve<3>, range: SourceRange) -> PreparedNurbsEnclosure<'_, 3> {
        PreparedNurbsEnclosure::prepare(
            curve.view(),
            range,
            PreparationLimits {
                max_controls: 3,
                max_work: 500,
            },
        )
        .unwrap()
    }

    #[test]
    fn rational_orbits_survive_clipping_and_frame_roundoff() {
        let frame = Placement3::rotate_y_then_translate(0.41, 100., -8., 13.);
        let mut scratch = EnclosureScratch::new(5).unwrap();
        for points in [
            [[4., 0., 0.], [4., 4., 0.], [0., 4., 0.]],
            [[4., 0., 0.], [4., 0., 1.], [3., 0., 1.]],
        ] {
            let curve = arc(points.map(|p| frame.transform_point(p)));
            for range in [
                SourceRange::UNIT,
                SourceRange {
                    parameters: [0.2, 0.9],
                    reversed: true,
                },
            ] {
                let source = prepare(&curve, range);
                let mut spans = vec![];
                source
                    .torus_spans(
                        frame,
                        [3., 1.],
                        1e-9,
                        &mut scratch,
                        || true,
                        |s| spans.push(s),
                    )
                    .unwrap();
                assert!(!spans.is_empty());
                for s in spans {
                    assert!(s.gap_upper < 1e-9);
                    for pair in [s.azimuth, s.meridian] {
                        assert!(pair.iter().any(|&[a, b]| a > 0. || b < 0.));
                    }
                }
            }
        }
    }

    #[test]
    fn interior_drift_and_budget_exhaustion_cannot_be_hidden_by_endpoints() {
        let curve = arc([[4., 0., 0.], [4., 0., 1.1], [3., 0., 1.]]);
        let source = prepare(&curve, SourceRange::UNIT);
        let query = |capacity, limit, radii| {
            let mut scratch = EnclosureScratch::new(capacity)?;
            let mut cost = 0;
            let mut gap = 0_f64;
            source.torus_spans(
                Placement3::IDENTITY,
                radii,
                1e-9,
                &mut scratch,
                || {
                    cost += 1;
                    cost <= limit
                },
                |s| gap = gap.max(s.gap_upper),
            )?;
            Ok((cost, gap))
        };
        let (cost, gap) = query(5, 1000, [3., 1.]).unwrap();
        assert!(gap > 0.029);
        assert_eq!(query(5, cost - 1, [3., 1.]), Err(EnclosureError::WorkLimit));
        assert_eq!(query(4, 1000, [3., 1.]), Err(EnclosureError::Capacity));
        assert_eq!(query(5, 1000, [1., 1.]), Err(EnclosureError::InvalidInput));
    }

    #[test]
    fn undefined_angles_are_refused_even_with_a_large_tolerance() {
        for point in [[0., 0., 1.], [3., 0., 0.]] {
            let curve = arc([point; 3]);
            let source = prepare(&curve, SourceRange::UNIT);
            assert_eq!(
                source.torus_spans(
                    Placement3::IDENTITY,
                    [3., 1.],
                    10.,
                    &mut EnclosureScratch::new(5).unwrap(),
                    || true,
                    |_| panic!()
                ),
                Err(EnclosureError::NumericLimit)
            );
        }
    }
}
