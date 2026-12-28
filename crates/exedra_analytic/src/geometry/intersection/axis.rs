// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Bounded intersections in coordinates along and across a line.
//! Callers choose how to treat endpoint events. In particular a winding
//! ray can retry in another direction, while a section has fixed geometry.

use super::super::ParameterRange;
use core::f64::consts::TAU;

#[derive(Debug, Clone, Copy)]
pub(crate) struct Hit {
    pub x: f64,
    pub uncertainty: f64,
    pub rising: bool,
    pub end: Option<usize>,
}

/// A straight piece has at most one isolated hit, or lies along the axis.
#[derive(Debug, Clone, Copy)]
pub(crate) enum Segment {
    Miss,
    Point(Hit),
    Along,
}

pub(crate) fn segment([a, b]: [[f64; 2]; 2], level: f64, allowance: f64) -> Option<Segment> {
    let [p, q] = [a[1] - level, b[1] - level];
    if ![a[0], b[0], p, q].into_iter().all(f64::is_finite) {
        return None;
    }
    let end = match (p.abs() <= allowance, q.abs() <= allowance) {
        (true, true) => return Some(Segment::Along),
        (true, false) => Some(0),
        (false, true) => Some(1),
        (false, false) if (p > 0.) == (q > 0.) => return Some(Segment::Miss),
        (false, false) => None,
    };
    let dy = q - p;
    let dx = b[0] - a[0];
    let x = end.map_or_else(|| a[0] - p / dy * dx, |i| [a, b][i][0]);
    let uncertainty = allowance * (1. + (dx / dy).abs());
    (x.is_finite() && dy.is_finite() && uncertainty.is_finite()).then_some(Segment::Point(Hit {
        x,
        uncertainty,
        rising: q > p,
        end,
    }))
}

pub(crate) fn unwrap_angle(t: f64, range: ParameterRange) -> f64 {
    let lo = range.bounds()[0];
    t + TAU * libm::ceil((lo - t) / TAU)
}

// Tangencies within the allowance have no reliable crossing multiplicity.
// Return None for the whole operation, including any preceding hits.
pub(crate) fn harmonic(
    [offset, cosine, sine]: [f64; 3],
    allowance: f64,
    mut emit: impl FnMut(f64, f64) -> Option<()>,
) -> Option<()> {
    let radius = libm::hypot(cosine, sine);
    let height = -offset;
    if !radius.is_finite() || !height.is_finite() {
        return None;
    }
    if height.abs() > radius + allowance {
        return Some(());
    }
    if (height.abs() - radius).abs() <= allowance {
        return None;
    }
    let phase = libm::atan2(sine, cosine);
    let angle = libm::acos(height / radius);
    // Bound angular sensitivity over the full height uncertainty.
    // Using allowance/radius misses near-end roots on grazing cuts.
    let speed =
        libm::sqrt((radius - height.abs() - allowance) * (radius + height.abs() + allowance));
    if !speed.is_finite() || speed <= 0. {
        return None;
    }
    let angular = 2. * allowance / speed;
    if !angular.is_finite() {
        return None;
    }
    for root in [phase + angle, phase - angle] {
        emit(root, angular)?;
    }
    Some(())
}

pub(crate) fn conic(
    center: [f64; 2],
    a: [f64; 2],
    b: [f64; 2],
    range: ParameterRange,
    level: f64,
    allowance: f64,
    mut emit: impl FnMut(Hit) -> Option<()>,
) -> Option<()> {
    harmonic([center[1] - level, a[1], b[1]], allowance, |root, error| {
        let [lo, hi] = range.bounds();
        let angular = 512. * f64::EPSILON * lo.abs().max(hi.abs()).max(1.) + error;
        let uncertainty = allowance + libm::hypot(a[0], b[0]) * angular;
        if !uncertainty.is_finite()
            || range.span() > TAU + 512. * f64::EPSILON
            || angular >= 0.5 * range.span()
        {
            return None;
        }
        let base = unwrap_angle(root, range);
        // Both endpoints of a closed turn are independent uses of the
        // seam vertex. A root just before lo must also be considered.
        for t in [base - TAU, base, base + TAU] {
            if t < lo - angular || t > hi + angular {
                continue;
            }
            let (s, c) = libm::sincos(t);
            let x = center[0] + a[0] * c + b[0] * s;
            let derivative = -a[1] * s + b[1] * c;
            if !x.is_finite() || !derivative.is_finite() || derivative.abs() <= allowance {
                return None;
            }
            let end = [lo, hi].iter().position(|e| (t - e).abs() <= angular);
            emit(Hit {
                x,
                uncertainty,
                rising: derivative > 0.,
                end,
            })?;
        }
        Some(())
    })
}

#[derive(Debug)]
pub(crate) enum Spline {
    Miss,
    Point(Hit),
    Ends([Hit; 2]),
}

// Both ends can meet the line while the intervening arc stays on
// one side. The whole control hull includes the chord on the line,
// so bound each half of the parameter interval separately.
//
// On the first half the last basis function is at most t^p, and
// the first at most (1-t)^p, with t normalized and p the degree.
// For p >= 2 their complement is at least 2t(1-t) >= 2t^p.
// Thus the far endpoint contributes at most half as much basis
// weight as the interior controls together. Reverse for the other
// half. For linear splines with interior controls the two endpoint
// functions have disjoint interiors of support.
fn end_hits<const N: usize>(
    curve: &super::super::NurbsCurve<N>,
    project: impl Fn([f64; N]) -> Option<[f64; 2]>,
    ends: [f64; 2],
    guard: f64,
    roundoff: f64,
) -> Option<Spline> {
    super::super::continuous(curve).ok()?;
    let [_, inside @ .., _] = curve.points() else {
        return None;
    };
    let sign = project(*inside.first()?)?[1].signum();
    let mut height = f64::INFINITY;
    let span = (ends[0] - ends[1]).abs();
    if !span.is_finite() {
        return None;
    }
    let mut width = span;
    for &p in inside {
        let [x, y] = project(p)?;
        if !x.is_finite() || !y.is_finite() || sign * y <= guard {
            return None;
        }
        height = height.min(sign * y);
        width = width.max((x - ends[0]).abs()).max((x - ends[1]).abs());
    }
    let ratio = if curve.order() == 2 {
        0.
    } else if let Some(weights) = curve.weights() {
        let [a, middle @ .., b] = weights else {
            return None;
        };
        a.max(*b) / middle.iter().copied().fold(f64::INFINITY, f64::min) * 0.5
    } else {
        0.5
    };
    // In the guard strip, interior controls can carry at most this
    // fraction of total rational weight. Include the far end as well.
    let fraction = (guard + roundoff) / (height + roundoff);
    let uncertainty = guard + width * fraction * (1. + ratio);
    if !uncertainty.is_finite() || 2. * uncertainty >= span {
        return None;
    }
    Some(Spline::Ends([0, 1].map(|i| Hit {
        x: ends[i],
        uncertainty,
        rising: (i == 0) == (sign > 0.),
        end: Some(i),
    })))
}

// A positive-weight clamped spline lies in the convex hull of its controls.
// When all controls except one end strictly clear the line on the same
// side, only that end can meet it. The widest ray from the endpoint to
// another control bounds the whole hull in the uncertainty strip.
pub(crate) fn spline<const N: usize>(
    curve: &super::super::NurbsCurve<N>,
    range: ParameterRange,
    project: impl Fn([f64; N]) -> Option<[f64; 2]>,
    guard: f64,
    roundoff: f64,
) -> Option<Spline> {
    let points = curve.points();
    let [lo, hi] = curve.domain();
    if range.bounds() != [lo, hi] || curve.knots()[0] != lo || curve.knots().last() != Some(&hi) {
        return None;
    }
    let first = project(points[0])?;
    let last = project(*points.last()?)?;
    let end = match (first[1].abs() <= roundoff, last[1].abs() <= roundoff) {
        (true, true) => return end_hits(curve, project, [first[0], last[0]], guard, roundoff),
        (true, false) => Some(0),
        (false, true) => Some(1),
        (false, false) => None,
    };
    if end.is_none() && first[1].is_sign_positive() != last[1].is_sign_positive() {
        super::super::continuous(curve).ok()?;
        return monotone_crossing(points, project, first, last, guard).map(Spline::Point);
    }
    let sign = if end == Some(0) {
        last[1].signum()
    } else {
        first[1].signum()
    };
    let x = if end == Some(1) { last[0] } else { first[0] };
    let mut slope = 0_f64;
    for (i, &p) in points.iter().enumerate() {
        if (i == 0 && end == Some(0)) || (i + 1 == points.len() && end == Some(1)) {
            continue;
        }
        let [t, y] = project(p)?;
        if !t.is_finite() || !y.is_finite() || sign * y <= guard {
            return None;
        }
        slope = slope.max((t - x).abs() / (y.abs() - roundoff));
    }
    if end.is_none() {
        return Some(Spline::Miss);
    }
    let uncertainty = guard + (guard + roundoff) * slope;
    (x.is_finite() && uncertainty.is_finite()).then_some(Spline::Point(Hit {
        x,
        uncertainty,
        rising: last[1] > first[1],
        end,
    }))
}

// Strict height order survives positive-weight knot insertion and
// subdivision. On each resulting rational Bezier span the derivative
// numerator is a sum of weighted pairwise height differences of the
// same sign. Continuity therefore gives exactly one crossing.
//
// Bound its parameter without assuming a chord is the curve. Every
// point obeys the control bounds on x - slope*y, including where y=0.
// A loose strip costs resolution in the sweep, never a missing root.
fn monotone_crossing<const N: usize>(
    controls: &[[f64; N]],
    project: impl Fn([f64; N]) -> Option<[f64; 2]>,
    [x, y]: [f64; 2],
    [u, v]: [f64; 2],
    guard: f64,
) -> Option<Hit> {
    use super::super::enclosure::Enclosure as I;
    let rising = v > y;
    let slope = (u - x) / (v - y);
    if !slope.is_finite() || y.abs() <= guard || v.abs() <= guard {
        return None;
    }
    let mut lower = f64::INFINITY;
    let mut upper = f64::NEG_INFINITY;
    let mut previous = None;
    for &p in controls {
        let [a, b] = project(p)?;
        if let Some(last) = previous
            && (if rising { b - last } else { last - b }) <= 2. * guard
        {
            return None;
        }
        previous = Some(b);
        let residual = I::exact(a).sub(I::exact(slope).mul(I::exact(b)));
        lower = lower.min(residual.lo);
        upper = upper.max(residual.hi);
    }
    let mid = lower.midpoint(upper);
    let uncertainty = ((mid - lower).max(upper - mid) + guard * (1. + slope.abs())).next_up();
    (mid.is_finite() && uncertainty.is_finite()).then_some(Hit {
        x: mid,
        uncertainty,
        rising,
        end: None,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use alloc::vec::Vec;
    #[test]
    fn affine_hits_distinguish_a_run_from_a_nearby_endpoint() {
        assert!(matches!(
            segment([[1., 0.], [2., 0.]], 0., 1e-9),
            Some(Segment::Along)
        ));
        let Some(Segment::Point(hit)) = segment([[3., 0.], [1., 2.]], 0., 1e-9) else {
            panic!()
        };
        assert_eq!((hit.end, hit.x, hit.rising), (Some(0), 3., true));
        let Some(Segment::Point(hit)) = segment([[1., 2.], [3., 0.]], 1., 1e-9) else {
            panic!()
        };
        assert_eq!((hit.end, hit.x, hit.rising), (None, 2., false));
        assert!(matches!(
            segment([[1., 2.], [3., 0.]], -1., 1e-9),
            Some(Segment::Miss)
        ));
    }

    #[test]
    fn rational_control_hulls_distinguish_end_hits_crossings_and_returns() {
        use crate::geometry::NurbsCurve;
        use alloc::vec;
        let cut = |heights: [f64; 4]| {
            let points = heights
                .into_iter()
                .enumerate()
                .map(|(i, h)| [i as f64, h])
                .collect();
            let curve = NurbsCurve::new(
                3,
                vec![0., 0., 0., 0.4, 1., 1., 1.],
                points,
                Some(vec![1., 4., 2., 1.]),
            )
            .unwrap();
            spline(&curve, ParameterRange::UNIT, Some, 1e-8, 1e-13)
        };
        assert!(matches!(cut([1., 3., 2., 1.]), Some(Spline::Miss)));
        assert!(matches!(
            cut([0., 2., 1., 2.]),
            Some(Spline::Point(Hit {
                end: Some(0),
                rising: true,
                ..
            }))
        ));
        assert!(matches!(
            cut([2., 2., 1., 0.]),
            Some(Spline::Point(Hit {
                end: Some(1),
                rising: false,
                ..
            }))
        ));
        let Some(Spline::Point(hit)) = cut([-1., 0., 1., 2.]) else {
            panic!()
        };
        assert_eq!(hit.end, None);
        assert!((hit.x - 1.).abs() <= hit.uncertainty && hit.uncertainty < 1e-7);
        for sign in [-1., 1.] {
            let Some(Spline::Ends([a, b])) = cut([0., sign, 2. * sign, 0.]) else {
                panic!()
            };
            assert_eq!([a.end, b.end], [Some(0), Some(1)]);
            assert_eq!([a.rising, b.rising], [sign > 0., sign < 0.]);
            assert_eq!([a.x, b.x], [0., 3.]);
        }
        assert!(cut([0., -1., 1., 0.]).is_none());
        assert!(cut([0., 0., 1., 0.]).is_none());
        assert!(cut([1., -1., -1., 1.]).is_none());
        assert!(cut([0., 1e-10, 1., 2.]).is_none());
        assert!(cut([-1., 2., 1., 3.]).is_none());
    }

    fn hits(lo: f64, hi: f64, y: f64) -> Option<Vec<Hit>> {
        let mut hits = Vec::new();
        conic(
            [0.; 2],
            [2., 0.],
            [0., 1.],
            ParameterRange::new(lo, hi).unwrap(),
            y,
            1e-10,
            |h| {
                hits.push(h);
                Some(())
            },
        )?;
        Some(hits)
    }
    #[test]
    fn periodic_roots_distinguish_constants_and_grazing() {
        let mut roots = Vec::new();
        for (offset, amplitude, complete) in [
            (1., 0., true),
            (0., 0., false),
            (1., 1., false),
            (0., 1., true),
        ] {
            let result = harmonic([offset, 0., amplitude], 1e-9, |root, error| {
                roots.push((root, error));
                Some(())
            });
            assert_eq!(result.is_some(), complete);
        }
        assert_eq!(roots.len(), 2);
        for (angle, error) in roots {
            assert!(libm::sin(angle).abs() <= error && error < 1e-8);
        }
    }

    #[test]
    fn full_turn_preserves_both_uses_of_a_seam() {
        let hits = hits(0., TAU, 0.).unwrap();
        assert_eq!(hits.len(), 3);
        assert_eq!(hits.iter().filter(|h| h.rising).count(), 2);
        for end in [0, 1] {
            assert!(hits.iter().any(|h| h.end == Some(end) && h.x == 2.));
        }
    }
    #[test]
    fn clipped_or_uncertain_roots_are_distinct() {
        assert!(hits(-0.2, 0.2, 0.5).unwrap().is_empty());
        let a = hits(6., 6.5, 0.).unwrap();
        assert_eq!(a.len(), 1);
        assert_eq!(a[0].end, None);
        assert!(a[0].uncertainty >= 1e-10);
        assert!(hits(0., TAU, 1.).is_none());
        assert!(hits(0., TAU, 1. + 1e-12).is_none());
        assert!(hits(0., TAU, 1. + 1e-8).unwrap().is_empty());
    }
}
