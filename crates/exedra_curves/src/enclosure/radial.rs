// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Whole-span residuals for cylindrical and conical supports.

use super::{
    EnclosureError, EnclosureScratch, I, PreparedNurbsEnclosure, RationalControl, checked,
};
use exedra_math::Placement3;

impl PreparedNurbsEnclosure<'_, 3> {
    /// Bounds the distance of every point of the bounded source to a cylinder
    /// or the positive-radius portion of a cone, in world units.
    ///
    /// The support is the image under `frame` of circles at local heights `z`
    /// with radius `radius + slope * z > 0`. Use a rigid frame and zero slope
    /// for a circular cylinder. Frame roundoff is included in the bound.
    /// This proves support agreement only. It determines neither parameters
    /// along a trim nor which side of a seam an occurrence belongs to.
    ///
    /// Each clipped rational Bezier span costs quadratic work in the order.
    /// Admission precedes lookup, control loads, blends, transformations and
    /// control-pair products. The query allocates nothing.
    ///
    /// # Errors
    /// Refuses nonfinite inputs or a nonpositive base radius, insufficient
    /// scratch or work, arithmetic failure, and spans for which positive radius
    /// and separation from the axis cannot be proved.
    pub fn radial_gap_upper(
        &self,
        frame: Placement3,
        radius: f64,
        slope: f64,
        scratch: &mut EnclosureScratch<3>,
        mut admit: impl FnMut() -> bool,
    ) -> Result<f64, EnclosureError> {
        if !radius.is_finite()
            || radius <= 0.
            || !slope.is_finite()
            || !frame.rows.iter().flatten().all(|v| v.is_finite())
        {
            return Err(EnclosureError::InvalidInput);
        }
        if !admit() {
            return Err(EnclosureError::WorkLimit);
        }
        let rows = frame.rows.map(|row| row.map(I::p));
        // For the radial columns a,b and a unit vector (u,v), 2|uv| <= 1.
        // Thus |au+bv|² <= max(a·a,b·b) + |a·b|, tight on a rigid frame.
        let dot = |i: usize, j: usize| {
            checked(rows.iter().fold(I::ZERO, |sum, row| sum + row[i] * row[j]))
        };
        let diagonal = dot(0, 0)?.hi.max(dot(1, 1)?.hi);
        let cross = dot(0, 1)?;
        let stretch = checked(I::p(diagonal) + I::p(cross.hi.max(-cross.lo)))?.sqrt();
        let mut maximum = None;
        self.visit_spans([0., 1.], scratch, None, &mut admit, |scratch, admit| {
            let controls = &mut scratch.row[..self.order()];
            let mut error = 0_f64;
            let mut minimum = f64::INFINITY;
            let degree = self.source.curve().order - 1;
            let mut binomial = I::ONE;
            for (i, control) in (0..=degree).zip(controls.iter_mut()) {
                if !admit() {
                    return Err(EnclosureError::WorkLimit);
                }
                // Take A^T as a candidate inverse and pay for its entire
                // reconstruction error. This affine residual on the controls
                // bounds the residual on their rational convex hull too.
                let d = core::array::from_fn::<_, 3, _>(|k| control.point[k] - rows[k][3]);
                let q = core::array::from_fn::<_, 3, _>(|k| {
                    rows[0][k] * d[0] + rows[1][k] * d[1] + rows[2][k] * d[2]
                });
                let residual = core::array::from_fn::<_, 3, _>(|k| {
                    let [a, b, c, _] = rows[k];
                    d[k] - (a * q[0] + b * q[1] + c * q[2])
                });
                error = error.max(checked(I::norm(residual))?.hi);
                let r = checked(I::p(radius) + I::p(slope) * q[2])?;
                if r.lo <= 0. {
                    return Err(EnclosureError::NumericLimit);
                }
                minimum = minimum.min(r.lo);
                control.point = [q[0], q[1], r];
                if i != 0 {
                    binomial =
                        checked(binomial * I::p(f64::from(degree - i + 1)) / I::p(f64::from(i)))?;
                }
                control.weight = checked(control.weight * binomial)?;
            }
            let residual = squared_residual_over_radius(controls, admit)?;
            // |rho²-r²|/r <= residual implies (rho/r)² >= 1-residual/minimum.
            // Pay for the actual radial displacement, dividing by 1+rho/r.
            let ratio_squared = checked(I::ONE - I::p(residual) / I::p(minimum))?;
            if ratio_squared.lo <= 0. {
                return Err(EnclosureError::NumericLimit);
            }
            let gap = checked(I::p(residual) / (I::ONE + ratio_squared.sqrt()))?;
            let bound = checked(I::p(error) + stretch * gap)?.hi;
            maximum = Some(bound.max(maximum.unwrap_or(0.)));
            Ok(())
        })?;
        maximum.ok_or(EnclosureError::NumericLimit)
    }
}

// With rho = hypot(x,y), |rho-r| <= |x²+y²-r²|/r. For homogeneous
// coordinates (X,Y,R,W) the latter equals |X²+Y²-R²|/(R W). Form
// degree-2d Bernstein coefficients of both polynomials by convolution.
// Each input weight already includes C(d,i), and C(2d,k) cancels in
// the ratio. Positive denominator coefficients make the exact function
// a convex combination of the signed ratios before taking absolute values.
fn squared_residual_over_radius(
    controls: &[RationalControl<3>],
    admit: &mut impl FnMut() -> bool,
) -> Result<f64, EnclosureError> {
    let degree = controls.len() - 1;
    let mut gap = 0_f64;
    for k in 0..=2 * degree {
        let mut numerator = I::ZERO;
        let mut denominator = I::ZERO;
        for i in k.saturating_sub(degree)..=degree.min(k) {
            if !admit() {
                return Err(EnclosureError::WorkLimit);
            }
            let (p, q) = (controls[i], controls[k - i]);
            let factor = p.weight * q.weight;
            let [x, y, r] = p.point;
            let [u, v, s] = q.point;
            numerator = numerator + factor * (x * u + y * v - r * s);
            denominator = denominator + factor * r;
        }
        if checked(denominator)?.lo <= 0. {
            return Err(EnclosureError::NumericLimit);
        }
        let ratio = checked(checked(numerator)? / denominator)?;
        gap = gap.max(ratio.lo.abs()).max(ratio.hi.abs());
    }
    Ok(gap)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        NurbsCurve,
        enclosure::{PreparationLimits, SourceRange},
    };
    use alloc::vec;

    fn prepare(curve: &NurbsCurve<3>, range: SourceRange) -> PreparedNurbsEnclosure<'_, 3> {
        PreparedNurbsEnclosure::prepare(
            curve.view(),
            range,
            PreparationLimits {
                max_controls: 8,
                max_work: 500,
            },
        )
        .unwrap()
    }

    #[test]
    fn weighted_quarter_arc_with_changing_height_keeps_radial_cancellation() {
        let mut scratch = EnclosureScratch::new(3).unwrap();
        let frame = Placement3::rotate_y_then_translate(0.7, 12., -10., 8.);
        let curve = NurbsCurve::new(
            3,
            vec![0., 0., 0., 1., 1., 1.],
            [[1., 0., 2.], [1., 1., -5.], [0., 1., 3.]]
                .map(|p| frame.transform_point(p))
                .to_vec(),
            Some(vec![1., core::f64::consts::FRAC_1_SQRT_2, 1.]),
        )
        .unwrap();
        for reversed in [false, true] {
            for parameters in [[0., 1.], [0.2, 0.8]] {
                let source = prepare(
                    &curve,
                    SourceRange {
                        parameters,
                        reversed,
                    },
                );
                let gap = source
                    .radial_gap_upper(frame, 1., 0., &mut scratch, || true)
                    .unwrap();
                assert!(gap < 1e-11, "{gap}");
            }
        }
    }

    #[test]
    fn polynomial_cone_section_checks_signed_slope_and_rejects_the_other_nappe() {
        // x = 1-t², y = 2t and z = t², so rho = 1+z.
        let curve = NurbsCurve::new(
            3,
            vec![0., 0., 0., 1., 1., 1.],
            vec![[1., 0., 0.], [1., 1., 0.], [0., 2., 1.]],
            None,
        )
        .unwrap();
        let source = prepare(&curve, SourceRange::UNIT);
        let mut scratch = EnclosureScratch::new(3).unwrap();
        let mut gap =
            |frame, slope| source.radial_gap_upper(frame, 1., slope, &mut scratch, || true);
        assert!(gap(Placement3::IDENTITY, 1.).unwrap() < 1e-12);
        assert_eq!(
            gap(Placement3::IDENTITY, -1.),
            Err(EnclosureError::NumericLimit)
        );
        // Squaring alone would accept the exact opposite nappe r = -1-z.
        assert_eq!(
            gap(Placement3::translate(0., 0., -2.), -1.),
            Err(EnclosureError::NumericLimit)
        );
    }

    #[test]
    fn clipped_spans_ignore_distant_controls_but_include_interior_excursions() {
        let curve = NurbsCurve::new(
            2,
            vec![0., 0., 1., 2., 3., 3.],
            vec![[1., 0., 0.], [1., 0., 1.], [1.1, 0., 2.], [1., 0., 3.]],
            None,
        )
        .unwrap();
        let mut scratch = EnclosureScratch::new(2).unwrap();
        let mut gap = |end| {
            prepare(
                &curve,
                SourceRange {
                    parameters: [0.25, end],
                    reversed: true,
                },
            )
            .radial_gap_upper(Placement3::IDENTITY, 1., 0., &mut scratch, || true)
            .unwrap()
        };
        assert!(gap(1.) < 1e-12);
        assert!((0.001..0.00101).contains(&gap(1.01)));
        assert!(gap(3.) >= 0.1);
    }

    #[test]
    fn parallel_generator_keeps_a_tight_bound_near_tolerance() {
        for scale in [1e-6, 1., 1e6] {
            let x = scale * 1.00001;
            let curve = NurbsCurve::line([x, 0., 0.], [x, 0., scale]).unwrap();
            let source = prepare(&curve, SourceRange::UNIT);
            let mut scratch = EnclosureScratch::new(2).unwrap();
            let bound = source
                .radial_gap_upper(Placement3::IDENTITY, scale, 0., &mut scratch, || true)
                .unwrap();
            assert!(bound >= x - scale && bound <= 1.001 * (x - scale));
        }
    }

    #[test]
    fn fails_closed_on_axis_contact_overflow_and_incomplete_work() {
        let mut scratch = EnclosureScratch::new(2).unwrap();
        for x in [-1., f64::MAX] {
            let curve = NurbsCurve::line([1., 0., 0.], [x, 0., 1.]).unwrap();
            let source = prepare(&curve, SourceRange::UNIT);
            assert_eq!(
                source.radial_gap_upper(Placement3::IDENTITY, 1., 0., &mut scratch, || true),
                Err(EnclosureError::NumericLimit)
            );
        }
        let curve = NurbsCurve::line([1., 0., 0.], [1., 0., 1.]).unwrap();
        let source = prepare(&curve, SourceRange::UNIT);
        let run = |radius, scratch: &mut EnclosureScratch<3>, limit| {
            let mut visits = 0;
            let result = source.radial_gap_upper(Placement3::IDENTITY, radius, 0., scratch, || {
                visits += 1;
                visits <= limit
            });
            (result, visits)
        };
        assert_eq!(
            run(f64::NAN, &mut scratch, 0).0,
            Err(EnclosureError::InvalidInput)
        );
        assert_eq!(
            run(1., &mut EnclosureScratch::new(1).unwrap(), 100).0,
            Err(EnclosureError::Capacity)
        );
        let (ok, count) = run(1., &mut scratch, 100);
        assert!(ok.is_ok());
        for limit in 0..count {
            assert_eq!(
                run(1., &mut scratch, limit),
                (Err(EnclosureError::WorkLimit), limit + 1)
            );
        }
    }
}
