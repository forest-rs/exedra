// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

/// Outward arithmetic for analytic support comparisons. All defining
/// frame entries are authoritative f64 values; interval width covers operations,
/// not an arbitrary allowance proportional to the world datum.
#[derive(Copy, Clone)]
pub(super) struct Enclosure {
    pub(super) lo: f64,
    pub(super) hi: f64,
}
impl Enclosure {
    pub(super) fn finite(self) -> bool {
        self.lo.is_finite() && self.hi.is_finite()
    }
    pub(super) fn checked(lo: f64, hi: f64) -> Self {
        if lo.is_finite() && hi.is_finite() {
            Self { lo, hi }
        } else {
            Self {
                lo: f64::NEG_INFINITY,
                hi: f64::INFINITY,
            }
        }
    }
    pub(super) fn exact(x: f64) -> Self {
        Self { lo: x, hi: x }
    }
    pub(super) fn rounded_product(x: f64) -> Self {
        Self {
            lo: x.next_down(),
            hi: x.next_up(),
        }
    }
    pub(super) fn add(self, b: Self) -> Self {
        if !self.finite() || !b.finite() {
            return Self::checked(f64::NEG_INFINITY, f64::INFINITY);
        }
        Self::checked((self.lo + b.lo).next_down(), (self.hi + b.hi).next_up())
    }
    pub(super) fn sub(self, b: Self) -> Self {
        if !self.finite() || !b.finite() {
            return Self::checked(f64::NEG_INFINITY, f64::INFINITY);
        }
        Self::checked((self.lo - b.hi).next_down(), (self.hi - b.lo).next_up())
    }
    /// Scale by a single stored coefficient. Only two endpoint
    /// products are possible, with order reversed by a negative sign.
    pub(super) fn scale(self, factor: f64) -> Self {
        let (a, b) = if factor < 0. {
            (self.hi, self.lo)
        } else {
            (self.lo, self.hi)
        };
        Self::checked((a * factor).next_down(), (b * factor).next_up())
    }
    pub(super) fn mul(self, b: Self) -> Self {
        if !self.finite() || !b.finite() {
            return Self::checked(f64::NEG_INFINITY, f64::INFINITY);
        }
        let v = [
            self.lo * b.lo,
            self.lo * b.hi,
            self.hi * b.lo,
            self.hi * b.hi,
        ];
        if !v.into_iter().all(f64::is_finite) {
            return Self::checked(f64::NEG_INFINITY, f64::INFINITY);
        }
        Self::checked(
            v.into_iter().fold(f64::INFINITY, f64::min).next_down(),
            v.into_iter().fold(f64::NEG_INFINITY, f64::max).next_up(),
        )
    }
    pub(super) fn div(self, b: Self) -> Option<Self> {
        if !self.finite() || !b.finite() || (b.lo <= 0.0 && b.hi >= 0.0) {
            return None;
        }
        let v = [
            self.lo / b.lo,
            self.lo / b.hi,
            self.hi / b.lo,
            self.hi / b.hi,
        ];
        let result = Self {
            lo: v.into_iter().fold(f64::INFINITY, f64::min).next_down(),
            hi: v.into_iter().fold(f64::NEG_INFINITY, f64::max).next_up(),
        };
        (result.lo.is_finite() && result.hi.is_finite()).then_some(result)
    }
    pub(super) fn magnitude(self) -> f64 {
        if self.finite() {
            self.lo.abs().max(self.hi.abs())
        } else {
            f64::INFINITY
        }
    }
}
pub(super) fn project(a: [Enclosure; 3], b: [f64; 3]) -> Enclosure {
    (0..3).fold(Enclosure::exact(0.), |s, i| s.add(a[i].scale(b[i])))
}
pub(super) fn enclosure_dot(a: [Enclosure; 3], b: [Enclosure; 3]) -> Enclosure {
    (0..3).fold(Enclosure::exact(0.0), |s, i| s.add(a[i].mul(b[i])))
}
pub(super) fn enclosure_cross(a: [Enclosure; 3], b: [Enclosure; 3]) -> [Enclosure; 3] {
    core::array::from_fn(|i| {
        a[(i + 1) % 3]
            .mul(b[(i + 2) % 3])
            .sub(a[(i + 2) % 3].mul(b[(i + 1) % 3]))
    })
}

// Evaluate the alternating Taylor series for cos(x) and sin(x)/x
// from the inside out. The omitted factor lies in [0,1]
// since successive term magnitudes decrease. Until the final step
// each divisor is at least 12, so for |x| <= 2 both input factors
// are nonnegative and the extremal products use matching endpoints.
pub(super) fn sin_cos_enclosure(x: Enclosure) -> Option<(Enclosure, Enclosure)> {
    if !x.finite() || x.magnitude() > 2.0 {
        return None;
    }
    let square = x.mul(x);
    let step = |factor: Enclosure, divisor: f64| {
        let lo = ((square.lo.max(0.) * factor.lo).next_down() / divisor).next_down();
        let hi = ((square.hi * factor.hi).next_up() / divisor).next_up();
        Enclosure {
            lo: (1. - hi).next_down(),
            hi: (1. - lo).next_up(),
        }
    };
    let mut sinc = Enclosure::checked(0., 1.);
    let mut cosine = sinc;
    // Below 0.8 radians the order-18 term in cosine is already
    // below 3e-18. Retain the enclosure of the entire omitted tail.
    let terms = if x.magnitude() <= 0.8 { 9_u32 } else { 12 };
    for k in (1..=terms).rev() {
        let n = f64::from(2 * k);
        sinc = step(sinc, n * (n + 1.));
        cosine = step(cosine, n * (n - 1.));
    }
    Some((x.mul(sinc), cosine))
}

pub(super) fn unit_arc_ends([lo, hi]: [f64; 2]) -> Option<[[Enclosure; 2]; 2]> {
    if lo < -32. || hi > 32. || hi - lo >= core::f64::consts::TAU {
        return None;
    }
    Some([unit_angle(lo)?, unit_angle(hi)?])
}

pub(super) fn unit_angle(x: f64) -> Option<[Enclosure; 2]> {
    use core::f64::consts::FRAC_PI_2;
    if !x.is_finite() || x.abs() > 32. {
        return None;
    }
    // The quadrant is only a choice of reduction. Include the error
    // in pi/2 before subtracting, even at an exact stored multiple.
    let turns = libm::round(x / FRAC_PI_2);
    let quadrant = Enclosure::checked(FRAC_PI_2.next_down(), FRAC_PI_2.next_up());
    let reduced = Enclosure::exact(x).sub(quadrant.scale(turns));
    let (s, c) = sin_cos_enclosure(reduced)?;
    let neg = |x: Enclosure| Enclosure {
        lo: -x.hi,
        hi: -x.lo,
    };
    #[expect(clippy::cast_possible_truncation, reason = "at most 21 quarter turns")]
    let index = turns as i32;
    Some(match index.rem_euclid(4) {
        0 => [c, s],
        1 => [neg(s), c],
        2 => [neg(c), neg(s)],
        _ => [s, neg(c)],
    })
}

// Cartesian ranges on the unit equator. Enclose the endpoints and
// every possible interior extremum. Outside the bounded reduction range
// the caller retains a full orbit.
pub(crate) fn unit_arc_bounds([lo, hi]: [f64; 2]) -> Option<[[f64; 2]; 2]> {
    use core::f64::consts::FRAC_PI_2;
    let [a, b] = unit_arc_ends([lo, hi])?;
    let mut ranges: [[_; 2]; 2] =
        core::array::from_fn(|k| [a[k].lo.min(b[k].lo), a[k].hi.max(b[k].hi)]);
    let quadrant = Enclosure::checked(FRAC_PI_2.next_down(), FRAC_PI_2.next_up());
    // 21 quarter turns exceed 32 radians. Include a critical point
    // even when interval arithmetic cannot distinguish it from an end.
    for i in -20_i32..=20 {
        let angle = quadrant.mul(Enclosure::exact(f64::from(i)));
        if angle.hi >= lo && angle.lo <= hi {
            match i.rem_euclid(4) {
                0 => ranges[0][1] = 1.0,
                1 => ranges[1][1] = 1.0,
                2 => ranges[0][0] = -1.0,
                _ => ranges[1][0] = -1.0,
            }
        }
    }
    Some(ranges)
}

pub(super) fn norm_upper<const N: usize>(vector: [Enclosure; N]) -> Option<f64> {
    let square = vector.into_iter().fold(0., |sum, n| {
        let bound = n.magnitude();
        (sum + (bound * bound).next_up()).next_up()
    });
    if !square.is_finite() || square <= 0.0 {
        return None;
    }
    // sqrt is only a starting estimate. Outward multiplication independently
    // certifies its upper endpoint; an unexpected approximation falls back.
    let mut length = libm::sqrt(square);
    let mut certified = false;
    for _ in 0..4 {
        length = length.next_up();
        if (length * length).next_down() >= square {
            certified = true;
            break;
        }
    }
    if !certified || !length.is_finite() {
        return None;
    }
    Some(length)
}

// Use the direction from the chord to the query as a candidate separating
// axis. Its accuracy is immaterial. Only outward bounds over every control
// can exclude the convex hull of a positive-weight span.
pub(crate) fn hull_excludes_point(hull: &[[f64; 3]], p: [f64; 3], tolerance: f64) -> bool {
    use exedra_math::{dot, scale, sub};
    let [a, .., b] = hull else { return false };
    let d = sub(*b, *a);
    let v = sub(p, *a);
    let axis = sub(v, scale(d, dot(v, d) / dot(d, d)));
    let Some(length) = norm_upper(axis.map(Enclosure::exact)) else {
        return false;
    };
    let limit = (tolerance * length).next_up();
    hull.iter().all(|q| {
        let delta = core::array::from_fn(|i| Enclosure::exact(p[i]).sub(Enclosure::exact(q[i])));
        project(delta, axis).lo > limit
    })
}

// Signed difference of squared radial distances for a displacement
// from the frame origin. Scale both terms by the squared determinant
// to avoid inverting the stored frame or assuming exact orthonormality.
pub(super) fn cylinder_residual(
    cylinder: &super::Cylinder,
) -> impl Fn([Enclosure; 3]) -> Enclosure {
    let wall = cylinder.frame();
    let axis = |i| wall.rows.map(|r| Enclosure::exact(r[i]));
    let u = enclosure_cross(axis(1), axis(2));
    let v = enclosure_cross(axis(2), axis(0));
    let r = enclosure_dot(axis(0), u).scale(cylinder.radius());
    let target = r.mul(r);
    move |p| {
        let x = enclosure_dot(p, u);
        let y = enclosure_dot(p, v);
        x.mul(x).add(y.mul(y)).sub(target)
    }
}

impl super::Curve {
    // Reject a conic before preparing a cubic chain when even a box
    // around one point cannot reach the cylinder. The dual axes map
    // that box to radial coordinates scaled by the frame determinant.
    // Overlap is inconclusive and never establishes correspondence.
    pub(crate) fn misses_cylinder(
        &self,
        range: super::ParameterRange,
        cylinder: &super::Cylinder,
        tolerance: f64,
    ) -> bool {
        let Some((frame, radii)) = self.harmonic() else {
            return false;
        };
        let wall = cylinder.frame();
        let residual = cylinder_residual(cylinder);
        let [lo, hi] = range.bounds();
        [lo, hi, lo.midpoint(hi)].into_iter().any(|t| {
            let Some([c, s]) = unit_angle(t) else {
                return false;
            };
            let p = core::array::from_fn(|i| {
                let row = frame.rows[i];
                Enclosure::exact(row[3])
                    .sub(Enclosure::exact(wall.rows[i][3]))
                    .add(c.scale(radii[0]).scale(row[0]))
                    .add(s.scale(radii[1]).scale(row[1]))
                    .add(Enclosure::checked(-tolerance, tolerance))
            });
            let delta = residual(p);
            delta.lo > 0. || delta.hi < 0.
        })
    }

    // A temporary cubic Hermite reference in edge fractions. For any
    // unit direction the fourth derivative of the projected conic is
    // bounded by the sum of the lengths of the two scaled axes. The
    // Hermite remainder on [0,h] is at most M t²(h-t)²/24, hence
    // M h⁴/384. This holds in the direction of the error itself.
    // Dyadic knots preserve the correspondence at every join.
    pub(crate) fn conic_reference(
        &self,
        range: super::ParameterRange,
        tolerance: f64,
        budget: &mut super::SourceBudget,
    ) -> Option<(Self, f64)> {
        use alloc::vec::Vec;
        let (frame, radii) = self.harmonic()?;
        let [lo, hi] = range.bounds();
        let span = Enclosure::exact(hi).sub(Enclosure::exact(lo));
        let axes = [0, 1].map(|i| frame.rows.map(|r| Enclosure::exact(r[i]).scale(radii[i])));
        let radius = (norm_upper(axes[0])? + norm_upper(axes[1])?).next_up();
        let mut n = 1_u32;
        let (third_step, remainder) = loop {
            let step = span.scale(1. / f64::from(n));
            let h2 = step.mul(step);
            let bound = h2.mul(h2).scale(radius).div(Enclosure::exact(384.))?;
            if bound.hi <= tolerance * 0.25 {
                break (step.div(Enclosure::exact(3.))?, bound.hi);
            }
            if n == 4096 {
                return None;
            }
            n *= 2;
        };
        // Each interior join shares a position and has three equal
        // knots. Check capacity before allocating. Preparation will
        // charge the controls against the same budget.
        let count = 3 * n as usize + 1;
        if count > budget.max_controls.saturating_sub(budget.controls) {
            budget.admit_controls(count)?;
        }
        if !budget.enclosures((u64::from(n) + 1) * 192) {
            return None;
        }
        let mut points = Vec::with_capacity(count);
        let mut knots = Vec::with_capacity(count + 4);
        knots.push(0.);
        let mut error = 0_f64;
        for i in 0..=n {
            let t = f64::from(i) / f64::from(n);
            let angle = Enclosure::exact(lo).add(span.scale(t));
            let x = angle.lo.midpoint(angle.hi);
            // Sine and cosine are 1-Lipschitz. Enclose both at the
            // exact angle before constructing the two tangent controls.
            let width = angle.sub(Enclosure::exact(x)).magnitude();
            let [c, s] = unit_angle(x)?.map(|v| v.add(Enclosure::checked(-width, width)));
            let pos: [_; 3] = core::array::from_fn(|k| {
                Enclosure::exact(frame.rows[k][3])
                    .add(axes[0][k].mul(c))
                    .add(axes[1][k].mul(s))
            });
            let offset: [_; 3] =
                core::array::from_fn(|k| axes[1][k].mul(c).sub(axes[0][k].mul(s)).mul(third_step));
            // The Bernstein weights form a convex combination. The
            // largest control error therefore covers every parameter.
            let mut push = |p: [Enclosure; 3]| {
                let v = p.map(|a| a.lo.midpoint(a.hi));
                let delta = core::array::from_fn::<_, 3, _>(|k| p[k].sub(Enclosure::exact(v[k])));
                error = error.max(norm_upper(delta)?);
                points.push(v);
                Some(())
            };
            if i > 0 {
                push(core::array::from_fn(|k| pos[k].sub(offset[k])))?;
            }
            push(pos)?;
            if i < n {
                push(core::array::from_fn(|k| pos[k].add(offset[k])))?;
            }
            knots.extend([t; 3]);
        }
        knots.push(1.);
        let curve = super::NurbsCurve::new(4, knots, points, None).ok()?;
        Some((Self::nurbs(curve).ok()?, (remainder + error).next_up()))
    }
}

/// Bound a full harmonic section in the actual support frame. The two
/// harmonic coefficients each come from a rounded axis/radius product.
pub(super) fn harmonic_gap(
    frame: exedra_math::Placement3,
    radius: f64,
    cone_slope: Option<f64>,
    [center, a, b]: [[f64; 3]; 3],
) -> f64 {
    let calculate = || -> Option<f64> {
        let axis = |i| frame.rows.map(|r| Enclosure::exact(r[i]));
        let dual = [
            enclosure_cross(axis(1), axis(2)),
            enclosure_cross(axis(2), axis(0)),
            enclosure_cross(axis(0), axis(1)),
        ];
        let determinant = enclosure_dot(axis(0), dual[0]);
        let radius = Enclosure::exact(radius);
        let coordinates = |p: [Enclosure; 3]| -> Option<[Enclosure; 3]> {
            Some([
                enclosure_dot(p, dual[0]).div(determinant)?.div(radius)?,
                enclosure_dot(p, dual[1]).div(determinant)?.div(radius)?,
                enclosure_dot(p, dual[2]).div(determinant)?.div(radius)?,
            ])
        };
        let delta = core::array::from_fn(|k| {
            Enclosure::exact(center[k]).sub(Enclosure::exact(frame.rows[k][3]))
        });
        let mut c = coordinates(delta)?;
        let mut a = coordinates(a.map(Enclosure::rounded_product))?;
        let mut b = coordinates(b.map(Enclosure::rounded_product))?;
        let one = Enclosure::exact(1.);
        // Normalize by the nominal radius. On a sphere compare |P|² to
        // one. On a cone substitute the local target radius for Z and
        // compare X² + Y² to (1 + slope * Z)² at the same height.
        let (constant, minimum) = if let Some(slope) = cone_slope {
            c[2] = one.add(c[2].scale(slope));
            a[2] = a[2].scale(slope);
            b[2] = b[2].scale(slope);
            let floor = c[2]
                .sub(Enclosure::exact(a[2].magnitude()))
                .sub(Enclosure::exact(b[2].magnitude()))
                .lo;
            if floor <= 0. || !floor.is_finite() {
                return None;
            }
            (Enclosure::exact(0.), Enclosure::exact(floor))
        } else {
            (one, one)
        };
        let product = |x: [Enclosure; 3], mut y: [Enclosure; 3]| {
            if cone_slope.is_some() {
                y[2] = y[2].scale(-1.);
            }
            enclosure_dot(x, y)
        };
        let aa = product(a, a);
        let bb = product(b, b);
        let half = Enclosure::exact(0.5);
        let coefficients = [
            product(c, c)
                .add(aa.mul(half))
                .add(bb.mul(half))
                .sub(constant),
            product(c, a).mul(Enclosure::exact(2.0)),
            product(c, b).mul(Enclosure::exact(2.0)),
            aa.sub(bb).mul(half),
            product(a, b),
        ];
        let residual = coefficients
            .into_iter()
            .fold(Enclosure::exact(0.0), |sum, c| {
                sum.add(Enclosure::exact(c.magnitude()))
            });
        // Sum of absolute matrix entries bounds the forward operator norm.
        let operator = frame
            .rows
            .into_iter()
            .flat_map(|r| [r[0], r[1], r[2]])
            .fold(Enclosure::exact(0.0), |sum, x| {
                sum.add(Enclosure::exact(x.abs()))
            });
        // |r - target| = |r² - target²| / (r + target). The positive
        // target floor excludes the opposite nappe and the apex.
        let bound = radius.mul(residual.div(minimum)?).mul(operator).hi;
        bound.is_finite().then_some(bound)
    };
    calculate().unwrap_or(f64::INFINITY)
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::f64::consts::FRAC_PI_2;

    #[test]
    fn a_radial_mismatch_can_rule_out_a_conic_before_subdivision() {
        use super::super::{Curve, ParameterRange, Surface};
        use exedra_math::Placement3;
        let frame = Placement3::translate(1e8, -1e8, 0.);
        let Surface::Cylinder(wall) = Surface::cylinder(frame, 1.).unwrap() else {
            unreachable!()
        };
        let shifted = Placement3::translate(1e8 + 0.5, -1e8, 0.);
        let arc = Curve::circle(shifted, 0.5).unwrap();
        let small = ParameterRange::new(-1e-5, 1e-5).unwrap();
        assert!(!arc.misses_cylinder(small, &wall, 1e-8));
        // Both ends touch the wall. Halfway around the circle the
        // curve runs through the axis.
        let full = ParameterRange::new(0., core::f64::consts::TAU).unwrap();
        assert!(arc.misses_cylinder(full, &wall, 1e-8));
        assert!(!arc.misses_cylinder(full, &wall, 1.));
    }

    #[test]
    fn cubic_reference_bounds_the_same_fraction_of_a_translated_ellipse() {
        use crate::geometry::{Curve, ParameterRange, SourceBudget};
        use exedra_math::Placement3;

        let frame =
            Placement3::from_axes([0., 1., 0.], [0., 0., 1.], [1., 0., 0.], [100., -50., 200.]);
        let ellipse = Curve::ellipse(frame, 0.04, 0.002).unwrap();
        let range = ParameterRange::new(-0.3, 4.8).unwrap();
        let tolerance = 1e-6;
        let fit = |budget: &mut SourceBudget| ellipse.conic_reference(range, tolerance, budget);
        let (curve, bound) = fit(&mut SourceBudget::default()).unwrap();
        let Curve::Nurbs(n) = &curve else {
            unreachable!()
        };
        let count = n.curve().points().len();
        assert!(count <= 100);
        assert!(bound <= tolerance);
        for i in 0..=1024 {
            let t = f64::from(i) / 1024.;
            let p = ellipse.evaluate(range.at(t).unwrap()).unwrap().point;
            let q = curve.evaluate(t).unwrap().point;
            assert!(exedra_math::norm(exedra_math::sub(p, q)) <= bound);
        }
        for mut budget in [
            SourceBudget::new(count - 1, u64::MAX),
            SourceBudget::new(count, 1),
        ] {
            assert!(fit(&mut budget).is_none());
            assert!(budget.refusal.is_some());
        }
    }

    #[test]
    fn scaling_agrees_with_a_singleton_interval_including_overflow() {
        let tiny = f64::from_bits(1);
        for (a, b) in [(-2., -1.), (-1., 2.), (-tiny, tiny), (1., f64::MAX)] {
            let x = Enclosure::checked(a, b);
            for coefficient in [-f64::MAX, -2., -tiny, -0., 0., tiny, 2., f64::MAX] {
                let scaled = x.scale(coefficient);
                let product = x.mul(Enclosure::exact(coefficient));
                assert_eq!([scaled.lo, scaled.hi], [product.lo, product.hi]);
            }
        }
    }

    #[test]
    fn quarter_turn_reduction_encloses_both_sides_of_each_cut() {
        for k in -40..=40 {
            // Odd multiples are reduction boundaries. Even multiples
            // put one component close to zero.
            let center = f64::from(k) * core::f64::consts::FRAC_PI_4;
            for t in [center.next_down(), center, center.next_up()] {
                let [cos, sin] = unit_angle(t).unwrap();
                assert!((cos.lo..=cos.hi).contains(&libm::cos(t)));
                assert!((sin.lo..=sin.hi).contains(&libm::sin(t)));
            }
        }
        assert!(unit_angle(32_f64.next_up()).is_none());
    }

    #[test]
    fn trigonometric_bounds_include_interior_extrema_and_sign_changes() {
        let tiny = f64::from_bits(1);
        for [a, b] in [
            [-2., 2.],
            [-2., -1.],
            [1., 2.],
            [-tiny, tiny],
            [-0.1, 0.2],
            [FRAC_PI_2.next_down(), FRAC_PI_2.next_up()],
        ] {
            let (s, c) = sin_cos_enclosure(Enclosure::checked(a, b)).unwrap();
            for x in [a, a.midpoint(b), b, -FRAC_PI_2, 0., FRAC_PI_2] {
                if (a..=b).contains(&x) {
                    assert!((s.lo..=s.hi).contains(&libm::sin(x)));
                    assert!((c.lo..=c.hi).contains(&libm::cos(x)));
                }
            }
        }
        assert!(sin_cos_enclosure(Enclosure::exact(2_f64.next_up())).is_none());
    }
}
