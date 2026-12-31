// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Bounded parameter curves for oblique sections of surfaces of revolution.

use super::{Curve, NurbsCurve, ParameterRange, Surface, TrimCurve, norm, sub};
use alloc::vec::Vec;
use core::f64::consts::TAU;

impl TrimCurve {
    /// Fit a circular section of a sphere, an elliptic section of a cone
    /// or a circular or elliptic arc on a cylinder in the surface chart.
    /// Prefer [`Self::from_conic`] for exact charts.
    ///
    /// The spatial edge stays analytic. The returned degree-one spline uses
    /// the original edge fraction and the projections of the supplied start
    /// and end vertices. Each knot interval has a whole-interval deviation
    /// bound in model units. The azimuth is unwrapped from the
    /// first point. A neighboring trim may need a whole-turn translation.
    ///
    /// Returns `None` for unsupported inputs, singular projections or when
    /// doubling the number of segments up to `max_segments` cannot meet
    /// `max_gap`. This does not check the arrangement of an entire loop.
    #[must_use]
    pub fn from_projected_conic(
        surface: &Surface,
        edge: &Curve,
        range: ParameterRange,
        vertices: [[f64; 3]; 2],
        max_gap: f64,
        max_segments: u32,
    ) -> Option<Self> {
        if !matches!(
            (surface, edge),
            (Surface::Sphere(_), Curve::Circle(_))
                | (Surface::Cone(_), Curve::Ellipse(_))
                | (Surface::Cylinder(_), Curve::Circle(_) | Curve::Ellipse(_))
        ) || !max_gap.is_finite()
            || max_gap <= 0.
        {
            return None;
        }
        let [a, b] = vertices.map(|p| surface.parameters(p));
        let (a, b) = (a?, b?);
        let mut n = 1_u32;
        while n <= max_segments {
            let mut points = Vec::new();
            points.try_reserve_exact(n as usize + 1).ok()?;
            let mut knots = Vec::new();
            knots.try_reserve_exact(n as usize + 3).ok()?;
            knots.push(0.);
            let mut angle = a[0];
            for i in 0..=n {
                let t = f64::from(i) / f64::from(n);
                let mut uv = if i == 0 {
                    a
                } else if i == n {
                    b
                } else {
                    surface.parameters(edge.evaluate(range.at(t)?)?.point)?
                };
                uv[0] += TAU * libm::round((angle - uv[0]) / TAU);
                angle = uv[0];
                points.push(uv);
                knots.push(t);
            }
            knots.push(1.);
            let trim = Self::Nurbs {
                curve: NurbsCurve::new(2, knots, points, None).ok()?,
                range: ParameterRange::UNIT,
            };
            if trim
                .correspondence_bound(surface, edge, range)
                .is_some_and(|gap| gap <= max_gap)
            {
                return Some(trim);
            }
            n = n.checked_mul(2)?;
        }
        None
    }
}

// For a single polynomial span, differences of the Bezier controls
// enclose derivatives with respect to the normalized edge fraction.
// Bound U and V separately to keep radians and lengths independent.
fn cylindrical_bezier(
    surface: &Surface,
    trim: &NurbsCurve<2>,
    interval: ParameterRange,
    edge: &Curve,
    range: ParameterRange,
) -> Option<f64> {
    let Surface::Cylinder(c) = surface else {
        return None;
    };
    let order = trim.order() as usize;
    let [lo, hi] = trim.domain();
    let domain = ParameterRange::new(lo, hi).ok()?;
    if !interval.bounds().into_iter().all(|t| domain.contains(t))
        || trim.weights().is_some()
        || order != trim.points().len()
        || !trim.knots()[..order].iter().all(|&k| k == lo)
        || !trim.knots()[order..].iter().all(|&k| k == hi)
    {
        return None;
    }
    let degree = f64::from(trim.order() - 1);
    // Restricting the span scales derivatives in edge fraction by the
    // interval ratio and its square. The original control hull still
    // encloses them everywhere on that subinterval.
    let scale = interval.span() / domain.span();
    if !scale.is_normal() {
        return None;
    }
    let derivative = |axis: usize| {
        let diff = |p: &[[f64; 2]]| p[1][axis] - p[0][axis];
        let d = trim
            .points()
            .windows(2)
            .map(|w| diff(w).abs())
            .fold(0., f64::max);
        let dd = trim
            .points()
            .windows(3)
            .map(|w| (diff(&w[1..]) - diff(w)).abs())
            .fold(0., f64::max);
        (
            degree * d * scale,
            degree * (degree - 1.) * dd * scale * scale,
        )
    };
    let (du, ddu) = derivative(0);
    let (dv, ddv) = derivative(1);
    // The radial acceleration is r (U'' tangent - U'^2 radial).
    let lift = c.radius() * (du * du + ddu) + ddv;
    let edge_bound = edge.sampling_radius()? * range.span() * range.span();
    let mut worst = 0_f64;
    const STEPS: u32 = 16;
    let steps = f64::from(STEPS);
    let samples = trim.view().sample(Some(interval.bounds()), STEPS).ok()?;
    if samples.points.len() != STEPS as usize + 1 {
        return None;
    }
    for (i, uv) in (0..=STEPS).zip(samples.points) {
        let t = f64::from(i) / steps;
        let delta = norm(sub(
            surface.evaluate(uv)?.point,
            edge.evaluate(range.at(t)?)?.point,
        ));
        if !delta.is_finite() {
            return None;
        }
        worst = worst.max(delta);
    }
    let dt = 8. * f64::EPSILON * lo.abs().max(hi.abs()) / interval.span();
    let rounding = dt * (c.radius() * du + dv);
    let bound = worst
        + rounding
        + (edge_bound + lift) * (1. + 8. * crate::geometry::FRAME_TOLERANCE) / (8. * steps * steps);
    bound.is_finite().then_some(bound)
}

// On each nonempty linear span, interpolate the residual at its two
// endpoints. The remaining difference is bounded by max |residual''|/8
// in local span fractions. Bound the edge and the lifted UV line separately.
pub(super) fn gap(
    surface: &Surface,
    trim: &NurbsCurve<2>,
    interval: ParameterRange,
    edge: &Curve,
    range: ParameterRange,
) -> Option<f64> {
    if trim.order() > 2 {
        return cylindrical_bezier(surface, trim, interval, edge, range);
    }
    if trim.order() != 2
        || trim.weights().is_some()
        || interval != ParameterRange::UNIT
        || trim.domain() != interval.bounds()
    {
        return None;
    }
    let knots = trim.knots();
    if knots[0] != 0. || knots[knots.len() - 1] != 1. {
        return None;
    }
    let mut worst = 0_f64;
    let radius = edge.sampling_radius()?;
    let residual = |uv, t| {
        let r = norm(sub(
            surface.evaluate(uv)?.point,
            edge.evaluate(range.at(t)?)?.point,
        ));
        r.is_finite().then_some(r)
    };
    let mut previous = 0.;
    for (i, &uv) in trim.points().iter().enumerate() {
        let t = knots[i + 1];
        let end = residual(uv, t)?;
        if i > 0 {
            let dt = t - knots[i];
            if dt <= 0. {
                return None;
            }
            let [u, v] = trim.points()[i - 1];
            let du = (uv[0] - u).abs();
            let dv = (uv[1] - v).abs();
            let lift = match surface {
                Surface::Cylinder(c) => c.radius() * du * du,
                Surface::Sphere(s) => s.radius() * (du + dv) * (du + dv),
                Surface::Cone(c) => {
                    c.radius_at(v)?.max(c.radius_at(uv[1])?) * du * du
                        + 2. * c.slope().abs() * du * dv
                }
                _ => return None,
            };
            let angle = range.span() * dt;
            // The two curves often bend together. Subdivide only the
            // proof so their common curvature costs fewer retained knots.
            let mut error = end.max(previous);
            for f in [0.25, 0.5, 0.75] {
                let point = [u + (uv[0] - u) * f, v + (uv[1] - v) * f];
                error = error.max(residual(point, knots[i] + dt * f)?);
            }
            let bound = error
                + (lift + radius * angle * angle) * (1. + 8. * crate::geometry::FRAME_TOLERANCE)
                    / (8. * 16.);
            if !bound.is_finite() {
                return None;
            }
            worst = worst.max(bound);
        }
        previous = end;
    }
    Some(worst)
}

#[cfg(test)]
mod tests {
    use super::*;
    use exedra_math::Placement3;

    #[test]
    fn a_polynomial_chart_must_follow_the_conic_between_its_endpoints() {
        let surface = Surface::cylinder(Placement3::IDENTITY, 1.).unwrap();
        let edge = Curve::circle(Placement3::IDENTITY, 1.).unwrap();
        let range = ParameterRange::new(0., 0.25).unwrap();
        let trim = |height| TrimCurve::Nurbs {
            curve: NurbsCurve::new(
                3,
                alloc::vec![3., 3., 3., 5., 5., 5.],
                alloc::vec![[0., 0.], [0.125, height], [0.25, 0.]],
                None,
            )
            .unwrap(),
            range: ParameterRange::new(3., 5.).unwrap(),
        };
        let bound = |t: &TrimCurve| t.correspondence_bound(&surface, &edge, range).unwrap();
        assert!(bound(&trim(0.)) < 1e-4);
        assert!(bound(&trim(0.4)) >= 0.2);
        let partial = match trim(0.) {
            TrimCurve::Nurbs { curve, .. } => TrimCurve::Nurbs {
                curve,
                range: ParameterRange::new(3., 4.).unwrap(),
            },
            _ => unreachable!(),
        };
        assert!(bound(&partial) > 0.12);
        let short = ParameterRange::new(0., 0.125).unwrap();
        assert!(
            partial
                .correspondence_bound(&surface, &edge, short)
                .unwrap()
                < 2e-5
        );
        let TrimCurve::Nurbs { curve, .. } = partial else {
            unreachable!()
        };
        let outside = TrimCurve::Nurbs {
            curve,
            range: ParameterRange::new(2., 4.).unwrap(),
        };
        assert_eq!(outside.correspondence_bound(&surface, &edge, short), None);
    }

    #[test]
    fn projected_sections_bound_the_entire_edge_across_the_azimuth_cut() {
        // On r = 1 + z, the plane z = x / 2 cuts an ellipse centered
        // at (2/3, 0, 1/3) with its major axis along (2, 0, 1).
        let cone = Surface::cone(Placement3::IDENTITY, 1., 1.).unwrap();
        let ellipse = Curve::ellipse(
            Placement3::rotate_y_then_translate(-libm::atan(0.5), 2. / 3., 0., 1. / 3.),
            2. * libm::sqrt(5.) / 3.,
            2. / libm::sqrt(3.),
        )
        .unwrap();
        let Curve::Ellipse(section) = &ellipse else {
            unreachable!()
        };
        assert!(crate::geometry::ellipse_support_gap(section, &cone) < 1e-10);
        let displaced = Surface::cone(Placement3::IDENTITY, 1.1, 1.).unwrap();
        assert!(crate::geometry::ellipse_support_gap(section, &displaced) > 0.05);
        let sphere = Surface::sphere(Placement3::IDENTITY, 1.).unwrap();
        let circle =
            Curve::circle(Placement3::rotate_x_then_translate(0.6, 0., 0., 0.), 1.).unwrap();
        let range = ParameterRange::new(2.5, 4.).unwrap();
        for (surface, curve) in [(sphere, circle), (cone, ellipse)] {
            let ends = range.bounds().map(|t| curve.evaluate(t).unwrap().point);
            let fit = |vertices, limit| {
                TrimCurve::from_projected_conic(&surface, &curve, range, vertices, 1e-4, limit)
            };
            assert!(fit(ends, 1).is_none());
            let trim = fit(ends, 256).unwrap();
            let bound = trim.correspondence_bound(&surface, &curve, range).unwrap();
            assert!(bound <= 1e-4);
            assert!(trim.evaluate(1.).unwrap()[0] > core::f64::consts::PI);
            for i in 0..=513 {
                let t = f64::from(i) / 513.;
                let p = curve.evaluate(range.at(t).unwrap()).unwrap().point;
                let q = surface.evaluate(trim.evaluate(t).unwrap()).unwrap().point;
                assert!(norm(sub(p, q)) <= bound);
            }
            let mut displaced = ends;
            displaced[0][1] += 0.1;
            assert!(fit(displaced, 256).is_none());
        }
    }

    #[test]
    fn only_the_bounded_arc_needs_to_follow_the_cylinder() {
        use crate::geometry::{ParameterDomain, SourceBudget};
        let cylinder = Surface::cylinder(Placement3::IDENTITY, 1.).unwrap();
        let circle = Curve::circle(
            Placement3::rotate_x_then_translate(core::f64::consts::FRAC_PI_2, 0., 0., 0.),
            1.,
        )
        .unwrap();
        let domain = ParameterDomain {
            u: ParameterRange::UNIT,
            v: ParameterRange::UNIT,
        };
        let gap = |range| {
            crate::body::support_gap_in(
                &circle,
                range,
                &cylinder,
                domain,
                None,
                0.002,
                &mut SourceBudget::default(),
            )
        };
        let fit = |range: ParameterRange| {
            TrimCurve::from_projected_conic(
                &cylinder,
                &circle,
                range,
                range.bounds().map(|t| circle.evaluate(t).unwrap().point),
                0.002,
                256,
            )
        };
        let short = ParameterRange::new(-0.05, 0.05).unwrap();
        let long = ParameterRange::new(0.05, TAU - 0.05).unwrap();
        let short_bound = gap(short);
        assert!(short_bound >= 1. - libm::cos(0.05) && short_bound <= 0.002);
        assert!(fit(short).is_some());
        assert!(gap(long) > 0.002);
        assert!(fit(long).is_none());
    }

    #[test]
    fn an_ellipse_on_the_opposite_cone_nappe_is_not_a_section() {
        let cone = Surface::cone(Placement3::IDENTITY, 1., 1.).unwrap();
        // r²=(1+z)² holds on both branches, but r must be positive.
        let Curve::Ellipse(back) =
            Curve::ellipse(Placement3::translate(0., 0., -2.), 1., 1.).unwrap()
        else {
            unreachable!()
        };
        assert!(!crate::geometry::ellipse_support_gap(&back, &cone).is_finite());
    }

    #[test]
    fn matching_endpoints_do_not_prove_an_angular_chord() {
        let sphere = Surface::sphere(Placement3::IDENTITY, 1.).unwrap();
        let circle = Curve::circle(Placement3::IDENTITY, 1.).unwrap();
        let range = ParameterRange::new(0., TAU).unwrap();
        let line = TrimCurve::Nurbs {
            curve: NurbsCurve::new(2, alloc::vec![0., 0., 1., 1.], alloc::vec![[0.,0.];2], None)
                .unwrap(),
            range: ParameterRange::UNIT,
        };
        assert!(line.correspondence_bound(&sphere, &circle, range).unwrap() >= 2.);
    }
}
