// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Simple chart loops with a convex enclosure per monotone piece.
//! Only use the hull operations of `BezierEnclosure`. Subdivision of these
//! controls would not in general enclose the original spline or projection.

use super::{Coedge, TrimCurve, outlines};
use alloc::vec::Vec;
use exedra_curves::enclosure::{BezierEnclosure, HullSeparation};

// Try whole control hulls before subdividing Bezier spans. The caller
// still sends faces with holes to the full profile checker. A periodic
// chart needs a cut outside the whole outline.
pub(super) fn applicable(
    surface: &super::Surface,
    spans: [f64; 2],
    curves: &[TrimCurve],
    gap: f64,
) -> bool {
    match surface {
        super::Surface::Plane(_) => curves.iter().any(|c| matches!(c, TrimCurve::Nurbs { .. })),
        super::Surface::Cylinder(_) | super::Surface::Cone(_) => {
            spans[0] < core::f64::consts::TAU - gap
                && curves
                    .iter()
                    .any(|c| matches!(c, TrimCurve::ProjectedRim { .. }))
        }
        super::Surface::Torus(_) => {
            spans.into_iter().all(|w| w < core::f64::consts::TAU - gap)
                && curves
                    .iter()
                    .any(|c| matches!(c, TrimCurve::ProjectedSpline { .. }))
        }
        _ => false,
    }
}

fn enclosure(c: &TrimCurve, gap: f64) -> Option<BezierEnclosure> {
    match c {
        TrimCurve::Line { start, end } if start != end => {
            BezierEnclosure::new(&[*start, *end], None).ok()
        }
        TrimCurve::ProjectedSpline { projection, .. } => {
            let points = projection.meridian_hull(c.evaluate(0.)?, c.evaluate(1.)?, gap)?;
            BezierEnclosure::new(&points, None).ok()
        }
        TrimCurve::ProjectedRim { rim, .. } => {
            // U is strictly monotone by construction. Trim the two
            // opposite corners off the UV box using the height bounds.
            let [a, b] = [c.evaluate(0.)?, c.evaluate(1.)?];
            let inset = rim.height_inset(gap)?.copysign(b[1] - a[1]);
            BezierEnclosure::new(&[a, [a[0], b[1] - inset], [b[0], a[1] + inset], b], None).ok()
        }
        TrimCurve::Nurbs { curve, range } => {
            let [lo, hi] = range.bounds();
            if curve.domain() != [lo, hi] || curve.knots()[0] != lo || *curve.knots().last()? != hi
            {
                return None;
            }
            crate::geometry::continuous(curve).ok()?;
            // Strict control order survives rational knot insertion
            // into Bezier spans. The entire curve stays in the original
            // convex hull, with no need to insert knots or change weights.
            let points = curve.points();
            if !(0..2).any(|k| {
                let sign = (points[points.len() - 1][k] - points[0][k]).signum();
                points.windows(2).all(|p| sign * (p[1][k] - p[0][k]) > gap)
            }) {
                return None;
            }
            BezierEnclosure::new(points, None).ok()
        }
        _ => None,
    }
}

pub(super) fn winding(curves: &[TrimCurve], uses: &[Coedge], gap: f64) -> Option<f64> {
    let n = curves.len();
    if n < 3 {
        return None;
    }
    let hulls = curves
        .iter()
        .map(|c| enclosure(c, gap))
        .collect::<Option<Vec<_>>>()?;
    let corner = |i: usize| hulls[i].endpoints()[usize::from(uses[i].reversed)];
    for (i, h) in hulls.iter().enumerate() {
        if h.endpoints()[usize::from(!uses[i].reversed)] != corner((i + 1) % n) {
            return None;
        }
        for (j, k) in hulls.iter().enumerate().skip(i + 1) {
            let adjacent = j == i + 1 || (i == 0 && j == n - 1);
            let expected = if adjacent {
                HullSeparation::SharedEndpoint
            } else {
                HullSeparation::Disjoint
            };
            if h.separation_by(k, 2. * gap)? != expected {
                return None;
            }
        }
    }
    // Interpolate to each chord at equal monotone coordinate. Each
    // graph stays simple and within its hull throughout the deformation.
    outlines::chord_winding(n, corner)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        body::EdgeId,
        geometry::{Curve, NurbsCurve, ParameterRange, Surface},
    };
    use alloc::vec;
    use exedra_math::Placement3;

    fn closed(first: TrimCurve, height: f64) -> Vec<TrimCurve> {
        let start = first.evaluate(0.).unwrap();
        let end = first.evaluate(1.).unwrap();
        let a = [end[0], height];
        let b = [start[0], height];
        vec![
            first,
            TrimCurve::Line { start: end, end: a },
            TrimCurve::Line { start: a, end: b },
            TrimCurve::Line {
                start: b,
                end: start,
            },
        ]
    }

    fn check(curves: &[TrimCurve], reversed: bool) -> Option<f64> {
        let uses = [0, 1, 2, 3].map(|i| Coedge {
            edge: EdgeId(i),
            reversed,
        });
        winding(curves, &uses, 1e-8)
    }

    #[test]
    fn positive_weight_smooth_spline_needs_clearance_for_every_control() {
        let spline = |y| TrimCurve::Nurbs {
            curve: NurbsCurve::new(
                3,
                vec![0., 0., 0., 0.5, 1., 1., 1.],
                vec![[0., 0.], [1., y], [2., y], [3., 0.]],
                Some(vec![1., 4., 2., 1.]),
            )
            .unwrap(),
            range: ParameterRange::UNIT,
        };
        let mut curves = closed(spline(0.75), 1.);
        assert_eq!(check(&curves, false), Some(1.));
        curves.reverse();
        assert_eq!(check(&curves, true), Some(-1.));
        // The same endpoint polygon hides two crossings of the top.
        assert_eq!(check(&closed(spline(2.), 1.), false), None);
        assert_eq!(check(&closed(spline(1. - 1e-9), 1.), false), None);
        if let TrimCurve::Line { end, .. } = &mut curves[0] {
            end[0] += 1e-15;
        }
        assert_eq!(check(&curves, true), None);
    }

    #[test]
    fn meridian_graph_requires_order_and_clearance_beyond_the_chord() {
        let torus = Surface::torus(Placement3::IDENTITY, 3., 1.).unwrap();
        let outline = |middle, last, width| {
            let curve = Curve::nurbs(
                NurbsCurve::new(
                    3,
                    vec![0., 0., 0., 1., 1., 1.],
                    vec![[4., 0., 0.], middle, last],
                    Some(vec![1., core::f64::consts::FRAC_1_SQRT_2, 1.]),
                )
                .unwrap(),
            )
            .unwrap();
            let trim = TrimCurve::from_projected_nurbs(&torus, &curve, ParameterRange::UNIT, 1e-3)
                .unwrap();
            let a = trim.evaluate(0.).unwrap();
            let b = trim.evaluate(1.).unwrap();
            let c = [width, b[1]];
            let d = [width, a[1]];
            vec![
                trim,
                TrimCurve::Line { start: b, end: c },
                TrimCurve::Line { start: c, end: d },
                TrimCurve::Line { start: d, end: a },
            ]
        };
        let arc = |width| outline([4., 0.02, 1.], [3., 0., 1.], width);
        let mut clear = arc(0.2);
        assert_eq!(check(&clear, false), Some(-1.));
        clear.reverse();
        assert_eq!(check(&clear, true), Some(1.));
        let crossing = arc(0.001);
        assert!(crossing[0].evaluate(0.5).unwrap()[0] > 0.001);
        assert_eq!(check(&crossing, false), None);
        let reversal = outline([4., 0., 0.02], [4., 0., 0.01], 0.2);
        assert!(reversal[0].evaluate(0.5).unwrap()[1] > reversal[0].evaluate(1.).unwrap()[1]);
        assert_eq!(check(&reversal, false), None);
    }

    #[test]
    fn projected_rim_clears_a_returning_line_even_at_a_shallow_join() {
        let cylinder = Surface::cylinder(Placement3::IDENTITY, 1.).unwrap();
        let project = |h| {
            let c = Curve::nurbs(
                NurbsCurve::new(
                    3,
                    vec![0., 0., 0., 1., 1., 1.],
                    vec![[1., 0., 0.], [1., 1., h], [0., 1., 1.]],
                    Some(vec![1., core::f64::consts::FRAC_1_SQRT_2, 1.]),
                )
                .unwrap(),
            )
            .unwrap();
            TrimCurve::from_revolved_nurbs(&cylinder, &c, ParameterRange::UNIT, 1e-8).unwrap()
        };
        let outline = |h| {
            let rim = project(h);
            let start = rim.evaluate(0.).unwrap();
            let end = rim.evaluate(1.).unwrap();
            let a = [-1., 1. - 1e-12];
            let b = [-1., 0.];
            vec![
                rim,
                TrimCurve::Line { start: end, end: a },
                TrimCurve::Line { start: a, end: b },
                TrimCurve::Line {
                    start: b,
                    end: start,
                },
            ]
        };
        let mut curves = outline(0.4);
        assert_eq!(check(&curves, false), Some(1.));
        curves.reverse();
        assert_eq!(check(&curves, true), Some(-1.));
        assert_eq!(check(&outline(1.2), false), None);
        assert_eq!(check(&outline(1.), false), None);
    }
}
