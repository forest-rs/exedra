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
pub(crate) fn conic(
    center: [f64; 2],
    a: [f64; 2],
    b: [f64; 2],
    range: ParameterRange,
    level: f64,
    allowance: f64,
    mut emit: impl FnMut(Hit) -> Option<()>,
) -> Option<()> {
    let radius = libm::hypot(a[1], b[1]);
    let height = level - center[1];
    if radius == 0. || !radius.is_finite() || !height.is_finite() {
        return None;
    }
    if height.abs() > radius + allowance {
        return Some(());
    }
    if (height.abs() - radius).abs() <= allowance {
        return None;
    }
    let phase = libm::atan2(b[1], a[1]);
    let angle = libm::acos(height / radius);
    // Bound angular sensitivity over the full height uncertainty.
    // Using allowance/radius misses near-end roots on grazing cuts.
    let speed =
        libm::sqrt((radius - height.abs() - allowance) * (radius + height.abs() + allowance));
    if !speed.is_finite() || speed <= 0. {
        return None;
    }
    let [lo, hi] = range.bounds();
    let angular = 512. * f64::EPSILON * lo.abs().max(hi.abs()).max(1.) + 2. * allowance / speed;
    let uncertainty = allowance + libm::hypot(a[0], b[0]) * angular;
    if !uncertainty.is_finite()
        || range.span() > TAU + 512. * f64::EPSILON
        || angular >= 0.5 * range.span()
    {
        return None;
    }
    for root in [phase + angle, phase - angle] {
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
    }
    Some(())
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
