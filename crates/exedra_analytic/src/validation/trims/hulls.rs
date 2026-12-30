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
// chart needs a clear cut or two copies of the same axial seam.
pub(super) fn applicable(
    surface: &super::Surface,
    domain: crate::geometry::ParameterDomain,
    uses: &[Coedge],
    curves: &[TrimCurve],
    gap: f64,
) -> bool {
    match surface {
        super::Surface::Plane(_) => curves.iter().any(|c| matches!(c, TrimCurve::Nurbs { .. })),
        super::Surface::Cylinder(_) | super::Surface::Cone(_) => {
            curves.iter().any(|c| {
                matches!(
                    c,
                    TrimCurve::ProjectedRim { .. }
                        | TrimCurve::ProjectedSpline { .. }
                        | TrimCurve::Harmonic { .. }
                )
            }) && (domain.u.span() < core::f64::consts::TAU - gap
                || paired_cut(domain.u.bounds(), uses, curves, gap)
                || separate_turns(curves, gap))
        }
        super::Surface::Torus(_) => {
            [domain.u.span(), domain.v.span()]
                .into_iter()
                .all(|w| w < core::f64::consts::TAU - gap)
                && curves
                    .iter()
                    .any(|c| matches!(c, TrimCurve::ProjectedSpline { .. }))
        }
        _ => false,
    }
}

// On at least one border, only the seam and its two incident edges
// may touch the cut. The other border may have additional contacts:
// winding() proves that they clear the same seam in the open chart.
// After wrapping there is nothing else on the opposite side to meet.
pub(super) fn paired_cut(
    [lo, hi]: [f64; 2],
    uses: &[Coedge],
    curves: &[TrimCurve],
    gap: f64,
) -> bool {
    use super::band::close;
    if !close(lo + core::f64::consts::TAU, hi) {
        return false;
    }
    let mut sides = [None; 2];
    let mut contacts = [0_usize; 2];
    for (co, curve) in uses.iter().zip(curves) {
        let Some([[a, b], _]) = curve.bounds() else {
            return false;
        };
        if a > lo + gap && b < hi - gap {
            continue;
        }
        // Projected rims advance strictly in angle. Their extrema,
        // like those of a straight segment, occur at the endpoints.
        if !matches!(
            curve,
            TrimCurve::Line { .. } | TrimCurve::ProjectedRim { .. }
        ) {
            return false;
        }
        for u in [a, b] {
            if close(u, lo) {
                contacts[0] += 1;
            } else if close(u, hi) {
                contacts[1] += 1;
            } else if !(lo + gap < u && u < hi - gap) {
                return false;
            }
        }
        if let TrimCurve::Line { start, end } = *curve {
            for (side, u) in [lo, hi].into_iter().enumerate() {
                if close(a, u) && close(b, u) {
                    sides[side] = Some((co, start, end));
                }
            }
        }
    }
    // Count both incidences at each vertex. Four incidences leave
    // exactly two vertices on the cut, the seam endpoints.
    if contacts.iter().any(|n| *n < 4 || !n.is_multiple_of(2)) {
        return false;
    }
    for (side, n) in contacts.into_iter().enumerate() {
        let Some((seam, start, end)) = sides[side] else {
            continue;
        };
        if n != 4 {
            continue;
        }
        let shift = if side == 0 {
            core::f64::consts::TAU
        } else {
            -core::f64::consts::TAU
        };
        return curves.iter().zip(uses).any(|(c, co)| {
            let TrimCurve::Line { start: a, end: b } = *c else {
                return false;
            };
            co.edge == seam.edge
                && co.reversed != seam.reversed
                && close(start[0] + shift, a[0])
                && close(end[0] + shift, b[0])
                && a[1] == start[1]
                && b[1] == end[1]
        });
    }
    false
}

// The mean value theorem bounds the displacement from the endpoint
// chord by the slope residual times the distance to the nearer end.
// The two triangles meet at the middle angular section.
fn axial_hull(c: &TrimCurve, gap: f64) -> Option<[[f64; 2]; 4]> {
    let a = c.evaluate(0.)?;
    let b = c.evaluate(1.)?;
    if matches!(c, TrimCurve::Line { .. }) {
        return Some([a, a, b, b]);
    }
    let TrimCurve::ProjectedRim { rim, .. } = c else {
        return None;
    };
    let [lo, hi] = rim.pitch?;
    let du = b[0] - a[0];
    if du.abs() <= gap {
        return None;
    }
    let dv = b[1] - a[1];
    let u = a[0].midpoint(b[0]);
    let v = a[1].midpoint(b[1]);
    let pad = gap * (1. + lo.abs().max(hi.abs()));
    let w = 0.5 * (du * lo - dv).abs().max((du * hi - dv).abs()) + pad;
    if !w.is_finite() {
        return None;
    }
    Some([a, [u, v - w], [u, v + w], b])
}

// Compare the whole chart with all its periodic translates. In
// V - pitch*U, shifting by a turn translates every point by the same
// amount. A linear functional has its extrema on the boundary.
pub(in crate::validation) fn separate_turns(curves: &[TrimCurve], gap: f64) -> bool {
    let mut pitch = 0.;
    let mut longest = gap;
    for c in curves {
        if let TrimCurve::ProjectedRim { rim, .. } = c
            && let Some([lo, hi]) = rim.pitch
        {
            let Some([[a, b], _]) = c.bounds() else {
                return false;
            };
            if b - a > longest {
                longest = b - a;
                pitch = lo.midpoint(hi);
            }
        }
    }
    if pitch == 0. || !pitch.is_finite() {
        return false;
    }
    let mut min = f64::INFINITY;
    let mut max = f64::NEG_INFINITY;
    let mut scale = 1_f64;
    for c in curves {
        let Some(points) = axial_hull(c, gap) else {
            return false;
        };
        for [u, v] in points {
            let h = v - pitch * u;
            if !h.is_finite() {
                return false;
            }
            min = min.min(h);
            max = max.max(h);
            scale = scale.max(v.abs()).max((pitch * u).abs());
        }
    }
    let guard = gap * (1. + pitch.abs()) + 4096. * f64::EPSILON * scale;
    let period = core::f64::consts::TAU * pitch.abs();
    period.is_finite() && max - min + guard < period
}

fn enclosure(c: &TrimCurve, gap: f64) -> Option<BezierEnclosure> {
    match c {
        TrimCurve::Line { start, end } if start != end => {
            BezierEnclosure::new(&[*start, *end], None).ok()
        }
        TrimCurve::Harmonic {
            cosine,
            sine,
            range,
            ..
        } if cosine[0] == 0. && sine[0] == 0. => {
            // U is affine, even if the adjacent generators lean in the
            // chart. For normalized fraction t the height residual from
            // the chord is at most M t(1-t)/2, where M bounds |V''|.
            // Two triangles with half-width M/4 at the midpoint cover
            // that parabola since t(1-t) <= min(t,1-t).
            let [a, b] = [c.evaluate(0.)?, c.evaluate(1.)?];
            let du = (b[0] - a[0]).abs();
            if du <= gap {
                return None;
            }
            let u = a[0].midpoint(b[0]);
            let v = a[1].midpoint(b[1]);
            if !(a[0].min(b[0]) < u && u < a[0].max(b[0])) {
                return None;
            }
            let h = range.span();
            let m = libm::hypot(cosine[1], sine[1]) * h * h;
            let w = 0.25 * m + gap * (1. + (b[1] - a[1]).abs() / du);
            BezierEnclosure::new(&[a, [u, v - w], [u, v + w], b], None).ok()
        }
        TrimCurve::ProjectedSpline { projection, .. } => {
            let points = projection.graph_hull(c.evaluate(0.)?, c.evaluate(1.)?, gap)?;
            BezierEnclosure::new(&points, None).ok()
        }
        TrimCurve::ProjectedRim { rim, .. } => {
            // A short, steep span can make a global slope bound extend
            // far past either end. If the controls prove the endpoints
            // are height extrema, use their tighter range instead.
            let axial = axial_hull(c, gap);
            if let Some([a, lo, hi, b]) = axial
                && hi[1] - lo[1] <= (b[1] - a[1]).abs()
            {
                return BezierEnclosure::new(&[a, lo, hi, b], None).ok();
            }
            let Some(inset) = rim.height_inset(gap) else {
                return BezierEnclosure::new(&axial?, None).ok();
            };
            let [a, b] = [c.evaluate(0.)?, c.evaluate(1.)?];
            let inset = inset.copysign(b[1] - a[1]);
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

// At a common endpoint a level edge can turn back almost tangent
// to a projected rim. If every secant has strictly signed pitch,
// the open rim and its chord both lie strictly on one side of the
// level. The same holds while interpolating between them. A tilted
// line, however slightly, would need a different comparison.
fn leaves_level(
    a: (&TrimCurve, &BezierEnclosure),
    b: (&TrimCurve, &BezierEnclosure),
    gap: f64,
) -> bool {
    let (rim, hull, start, end) = match (a, b) {
        ((TrimCurve::ProjectedRim { rim, .. }, hull), (TrimCurve::Line { start, end }, _))
        | ((TrimCurve::Line { start, end }, _), (TrimCurve::ProjectedRim { rim, .. }, hull)) => {
            (rim, hull, start, end)
        }
        _ => return false,
    };
    let [p, q] = hull.endpoints();
    start[1] == end[1]
        && (end[0] - start[0]).abs() > 2. * gap
        && (p[1] - q[1]).abs() > 2. * gap
        && rim.pitch.is_some_and(|[lo, hi]| lo > 0. || hi < 0.)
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
            if h.separation_by(k, 2. * gap) != Some(expected) {
                // Slope enclosures can extend far outside the source
                // bounds. A chart box also contains the whole graph
                // and its chord throughout the same straightening.
                if adjacent {
                    if leaves_level((&curves[i], h), (&curves[j], k), gap) {
                        continue;
                    }
                    return None;
                }
                let a = curves[i].bounds()?;
                let b = curves[j].bounds()?;
                if !(0..2).any(|axis| {
                    a[axis][1] + 2. * gap < b[axis][0] || b[axis][1] + 2. * gap < a[axis][0]
                }) {
                    return None;
                }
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
    fn oblique_section_checks_the_height_between_leaning_generators() {
        let arc = TrimCurve::Harmonic {
            origin: [-4., 0.],
            linear: [1., 0.],
            cosine: [0., 1.],
            sine: [0., 0.],
            range: ParameterRange::new(-1., 1.).unwrap(),
        };
        let outline = |height| {
            let mut curves = closed(arc.clone(), height);
            if let TrimCurve::Line { end, .. } = &mut curves[1] {
                end[0] += 0.01;
            }
            if let TrimCurve::Line { start, .. } = &mut curves[2] {
                start[0] += 0.01;
            }
            curves
        };
        let mut clear = outline(2.);
        assert_eq!(check(&clear, false), Some(1.));
        clear.reverse();
        assert_eq!(check(&clear, true), Some(-1.));
        // The slope hull reaches cos(1) + 1, but the chart maximum
        // is only 1. The top edge must clear that maximum.
        assert_eq!(check(&outline(1.05), false), Some(1.));
        assert_eq!(check(&outline(1. + 1e-10), false), None);
        assert_eq!(check(&outline(0.9), false), None);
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
    fn a_diagonal_graph_can_join_an_axial_line_to_a_parallel() {
        let cylinder = Surface::cylinder(Placement3::IDENTITY, 1.).unwrap();
        let curve = Curve::nurbs(
            NurbsCurve::new(
                3,
                vec![0., 0., 0., 1., 1., 1.],
                vec![
                    [1., 0., 0.],
                    [1., 0., 0.001],
                    [libm::cos(0.001), libm::sin(0.001), 0.001],
                ],
                None,
            )
            .unwrap(),
        )
        .unwrap();
        let trim =
            TrimCurve::from_projected_nurbs(&cylinder, &curve, ParameterRange::UNIT, 1e-6).unwrap();
        let a = trim.evaluate(0.).unwrap();
        let b = trim.evaluate(1.).unwrap();
        let c = [0.02, b[1]];
        let d = [0.02, -0.01];
        let e = [a[0], d[1]];
        let line = |start, end| TrimCurve::Line { start, end };
        let mut curves = [trim, line(b, c), line(c, d), line(d, e), line(e, a)];
        let uses = [0, 1, 2, 3, 4].map(|i| Coedge {
            edge: EdgeId(i),
            reversed: false,
        });
        assert_eq!(winding(&curves, &uses, 1e-8), Some(-1.));
        curves[4] = line(e, [a[0], a[1] + 1e-15]);
        assert_eq!(winding(&curves, &uses, 1e-8), None);
    }

    #[test]
    fn a_full_turn_requires_opposite_uses_of_one_seam() {
        let tau = core::f64::consts::TAU;
        let line = |start, end| TrimCurve::Line { start, end };
        let mut curves = [
            line([0., 0.], [tau, 0.]),
            line([tau, 0.], [tau, 1.]),
            line([tau, 1.], [0., 1.]),
            line([0., 0.], [0., 1.]),
        ];
        let mut uses = [0, 1, 2, 1].map(|i| Coedge {
            edge: EdgeId(i),
            reversed: false,
        });
        assert!(!paired_cut([0., tau], &uses, &curves, 1e-9));
        uses[3].reversed = true;
        assert!(paired_cut([0., tau], &uses, &curves, 1e-9));
        uses[3].edge = EdgeId(3);
        assert!(!paired_cut([0., tau], &uses, &curves, 1e-9));
        uses[3].edge = EdgeId(1);
        curves[3] = line([0., 0.], [0., 1.01]);
        assert!(!paired_cut([0., tau], &uses, &curves, 1e-9));
        curves[3] = line([0., 0.], [0., 1.]);
        let mut more = curves.to_vec();
        more.push(line([0., 2.], [1., 2.]));
        let mut extra = uses.to_vec();
        extra.push(uses[0]);
        assert!(!paired_cut([0., tau], &extra, &more, 1e-9));
    }

    #[test]
    fn a_return_to_one_border_must_have_a_clear_opposite_side() {
        let tau = core::f64::consts::TAU;
        let line = |start, end| TrimCurve::Line { start, end };
        let mut curves = vec![
            line([tau, 3.], [0., 3.]),
            line([0., 3.], [0., 2.]),
            line([0., 2.], [3., 2.]),
            line([3., 2.], [3., 1.25]),
            line([3., 1.25], [0., 1.25]),
            line([0., 1.25], [0., 0.]),
            line([0., 0.], [tau, 2.]),
            line([tau, 3.], [tau, 2.]),
        ];
        let mut uses = [0, 1, 2, 3, 4, 5, 6, 1]
            .map(|i| Coedge {
                edge: EdgeId(i),
                reversed: false,
            })
            .to_vec();
        uses[7].reversed = true;
        let check = |c: &[TrimCurve], u: &[Coedge]| paired_cut([0., tau], u, c, 1e-8);
        assert!(check(&curves, &uses));
        assert_eq!(winding(&curves, &uses, 1e-8), Some(1.));
        // The unrolled chart is still simple, but now the two low
        // vertical runs would coincide after identification.
        curves[6] = line([0., 0.], [tau, 0.]);
        curves.insert(7, line([tau, 0.], [tau, 2.]));
        uses.insert(
            7,
            Coedge {
                edge: EdgeId(7),
                reversed: false,
            },
        );
        assert_eq!(winding(&curves, &uses, 1e-8), Some(1.));
        assert!(!check(&curves, &uses));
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
    fn a_short_steep_span_does_not_set_the_height_of_the_whole_rim() {
        let cylinder = Surface::cylinder(Placement3::IDENTITY, 1.).unwrap();
        let project = |z| {
            let curve = Curve::nurbs(
                NurbsCurve::new(
                    2,
                    vec![0., 0., 0.5, 1., 1.],
                    vec![[1., 0., 0.], [1., 1e-5, z], [1., 0.002, 1.]],
                    None,
                )
                .unwrap(),
            )
            .unwrap();
            TrimCurve::from_revolved_nurbs(&cylinder, &curve, ParameterRange::UNIT, 1e-5).unwrap()
        };
        let outline = |z| {
            let rim = project(z);
            assert!(axial_hull(&rim, 1e-8).unwrap()[2][1] > 2.);
            let mut curves = closed(rim, 2.);
            if let TrimCurve::Line { end, .. } = &mut curves[2] {
                end[0] = -0.01;
            }
            if let TrimCurve::Line { start, .. } = &mut curves[3] {
                start[0] = -0.01;
            }
            curves
        };
        assert_eq!(check(&outline(0.7), false), Some(1.));
        assert_eq!(check(&outline(2.5), false), None);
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
        // A very small but strictly positive initial pitch is enough
        // for an exactly level return. A negative one crosses that
        // return before reaching the far endpoint.
        for h in [1e-12, -1e-12] {
            let rim = project(h);
            let a = rim.evaluate(0.).unwrap();
            let b = rim.evaluate(1.).unwrap();
            let c = [b[0], a[1]];
            let mut ring = [
                rim,
                TrimCurve::Line { start: b, end: c },
                TrimCurve::Line { start: c, end: a },
            ];
            assert_eq!(check(&ring, false), (h > 0.).then_some(-1.));
            ring.reverse();
            assert_eq!(check(&ring, true), (h > 0.).then_some(1.));
        }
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

#[cfg(test)]
mod turns {
    use super::*;
    use crate::{
        body::EdgeId,
        geometry::{Curve, NurbsCurve, ParameterRange, Surface},
    };
    use alloc::vec;
    use core::f64::consts::TAU;
    use exedra_math::Placement3;

    // Two rising polygonal helices travel farther than a complete turn.
    // The native edges are inscribed chords, projected onto the cylinder.
    fn helical_band(width: f64) -> Vec<TrimCurve> {
        let surface = Surface::cylinder(Placement3::IDENTITY, 1.).unwrap();
        let rim = |h| {
            let mut knots = vec![0.];
            knots.extend((0..=33).map(f64::from));
            knots.push(33.);
            let points = (0..=33)
                .map(|i| {
                    let u = f64::from(i) * TAU / 32.;
                    [libm::cos(u), libm::sin(u), h + u]
                })
                .collect();
            let c = Curve::nurbs(NurbsCurve::new(2, knots, points, None).unwrap()).unwrap();
            TrimCurve::from_revolved_nurbs(
                &surface,
                &c,
                ParameterRange::new(0., 33.).unwrap(),
                0.01,
            )
            .unwrap()
        };
        let (a, b) = (rim(0.), rim(width));
        let end = TrimCurve::Line {
            start: a.evaluate(1.).unwrap(),
            end: b.evaluate(1.).unwrap(),
        };
        let start = TrimCurve::Line {
            start: b.evaluate(0.).unwrap(),
            end: a.evaluate(0.).unwrap(),
        };
        vec![a, end, b, start]
    }
    #[test]
    fn a_rising_strip_can_cross_the_cut_but_must_clear_its_translate() {
        let mut uses = [0, 1, 2, 3].map(|i| Coedge {
            edge: EdgeId(i),
            reversed: i == 2,
        });
        let mut band = helical_band(0.5);
        assert!(separate_turns(&band, 1e-8));
        assert_eq!(winding(&band, &uses, 1e-8), Some(1.));
        uses.reverse();
        for co in &mut uses {
            co.reversed = !co.reversed;
        }
        band.reverse();
        assert_eq!(winding(&band, &uses, 1e-8), Some(-1.));
        assert!(separate_turns(&band, 1e-8));
        for width in [TAU, TAU + 0.1] {
            assert!(!separate_turns(&helical_band(width), 1e-8));
        }
    }
}
