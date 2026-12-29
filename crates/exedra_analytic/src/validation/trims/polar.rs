// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Nesting of a complete ellipse and one loop ordered about an interior point.

use super::{Coedge, Shape, TrimCurve, cross, dot, norm, sub};
use core::f64::consts::PI;

type Point = [f64; 2];

// Singular values of the map from the unit circle. The caller has already
// reserved arithmetic slack for chart coefficients and endpoints.
fn radii(a: Point, b: Point) -> [f64; 2] {
    let x = norm([a[0] + b[1], a[1] - b[0]]);
    let y = norm([a[0] - b[1], a[1] + b[0]]);
    [(x - y).abs() * 0.5, (x + y) * 0.5]
}

// All angles advance strictly by less than pi. Count crossings of a
// half-open ray instead of summing rounded angles. Shared vertices use
// the preceding edge's endpoint, as in the checked chart closure.
struct Sweep {
    pole: Point,
    sense: f64,
    last: Point,
    crossings: usize,
    min_sine: f64,
}

impl Sweep {
    fn advance(&mut self, point: Point) -> Option<()> {
        let a = self.last;
        let b = sub(point, self.pole);
        let sine = self.sense * cross(a, b) / (norm(a) * norm(b));
        if !(sine > 0. && sine.is_finite()) {
            return None;
        }
        self.min_sine = self.min_sine.min(sine);
        if a[1] <= 0. && b[1] > 0. {
            self.crossings += 1;
        }
        self.last = b;
        Some(())
    }
}

// Every active B-spline span uses a consecutive window of 'order'
// controls. Keep each window inside an open half-plane with a radial
// lower bound. Angular order of its controls then survives positive
// rational knot insertion and holds throughout the span.
fn window(points: &[Point], pole: Point) -> Option<[f64; 2]> {
    let first = sub(points[0], pole);
    let length = norm(first);
    if length == 0. {
        return None;
    }
    let axis = first.map(|x| x / length);
    let mut lo = length;
    let mut hi = length;
    for &p in &points[1..] {
        let v = sub(p, pole);
        lo = lo.min(dot(axis, v));
        hi = hi.max(norm(v));
    }
    Some([lo, hi])
}

fn check(
    curves: &[TrimCurve],
    uses: &[Coedge],
    pole: Point,
    sense: f64,
) -> Option<([f64; 2], f64)> {
    let end = |i: usize| curves[i].evaluate(if uses[i].reversed { 0. } else { 1. });
    let mut sweep = Sweep {
        pole,
        sense,
        last: sub(end(curves.len().checked_sub(1)?)?, pole),
        crossings: 0,
        min_sine: 1.,
    };
    let mut lo = f64::INFINITY;
    let mut hi = 0_f64;
    let mut include = |[a, b]: [f64; 2]| {
        lo = lo.min(a);
        hi = hi.max(b);
    };
    for (i, c) in curves.iter().enumerate() {
        match c {
            TrimCurve::Line { start, end } => include(window(&[*start, *end], pole)?),
            TrimCurve::Harmonic {
                origin,
                linear,
                cosine,
                sine,
                range,
            } if *linear == [0.; 2] && range.span() <= PI => {
                // Inside a convex ellipse, its angle about the pole
                // moves in the direction of traversal. The endpoint
                // test below excludes a sweep of pi or more.
                let sign = if uses[i].reversed { -sense } else { sense };
                if sign * cross(*cosine, *sine) <= 0. {
                    return None;
                }
                let [a, b] = radii(*cosine, *sine);
                let d = norm(sub(*origin, pole));
                include([a - d, b + d]);
            }
            TrimCurve::Nurbs { curve, range } => {
                let [a, b] = range.bounds();
                let order = curve.order() as usize;
                if curve.domain() != [a, b]
                    || curve.knots()[0] != a
                    || *curve.knots().last()? != b
                    || order > exedra_curves::intersect::MAX_ORDER
                {
                    return None;
                }
                crate::geometry::continuous(curve).ok()?;
                let points = curve.points();
                for row in points.windows(order) {
                    include(window(row, pole)?);
                }
                for j in 1..points.len() - 1 {
                    sweep.advance(
                        points[if uses[i].reversed {
                            points.len() - 1 - j
                        } else {
                            j
                        }],
                    )?;
                }
            }
            _ => return None,
        }
        sweep.advance(end(i)?)?;
    }
    (sweep.crossings == 1).then_some(([lo, hi], sweep.min_sine))
}

pub(super) fn nested(
    ellipse: &Shape,
    outer: bool,
    curves: &[TrimCurve],
    uses: &[Coedge],
    gap: f64,
) -> bool {
    let Shape::Ellipse {
        center,
        cosine,
        sine,
        ..
    } = *ellipse
    else {
        return false;
    };
    let sense = -ellipse.area().signum();
    let [a, b] = radii(cosine, sine);
    let proves = |pole| {
        let d = norm(sub(center, pole));
        if d + gap >= a {
            return false;
        }
        let Some(([lo, hi], sine)) = check(curves, uses, pole, sense) else {
            return false;
        };
        // Nonadjacent pieces are separated by at least one angular
        // step in either direction. Even at the smallest radius this
        // must leave clearance. Separate the two entire radial ranges.
        lo * sine > 2. * gap
            && if outer {
                hi + 2. * gap < a - d
            } else {
                b + d + 2. * gap < lo
            }
    };
    if proves(center) {
        return true;
    }
    // A radial line has no angle change at the ellipse center. Try
    // an interior witness on its inward normal. The full proof must
    // succeed again about this point, including both radial bounds.
    for (c, co) in curves.iter().zip(uses) {
        if let TrimCurve::Line { start, end } = *c {
            let [x, y] = sub(end, start);
            // A normal displacement h gives a radial segment of length L
            // a determinant of magnitude h*L. Aim for several times
            // the minimum clearance at the farther end.
            let length = norm([x, y]);
            if length <= gap {
                return false;
            }
            let reach = norm(sub(start, center)).max(norm(sub(end, center)));
            let step =
                if co.reversed { -sense } else { sense } * (8. * gap / length) * (reach / length);
            return proves([center[0] - y * step, center[1] + x * step]);
        }
    }
    false
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::body::EdgeId;
    use crate::geometry::{NurbsCurve, ParameterRange};
    use alloc::vec;

    fn ellipse(radius: f64, reversed: bool) -> Shape {
        Shape::Ellipse {
            center: [0.; 2],
            cosine: [radius, 0.],
            sine: [0., radius],
            reversed,
        }
    }

    #[test]
    fn count_complete_turns_and_bound_the_interiors_of_weighted_spans() {
        // A continuous rational curve with simple interior knots.
        let loop_curve = |tip: f64| {
            let mut p = vec![];
            for i in 0..16 {
                let t = PI * f64::from(i) / 8.;
                let r = if i == 6 { tip } else { 1. };
                p.push([r * libm::cos(t), r * libm::sin(t)]);
            }
            p.push(p[0]);
            let mut knots = vec![0., 0.];
            knots.extend((0..=15).map(f64::from));
            knots.extend([15., 15.]);
            let mut weights = vec![1.; 17];
            weights[6] = 10.;
            TrimCurve::Nurbs {
                curve: NurbsCurve::new(3, knots, p, Some(weights)).unwrap(),
                range: ParameterRange::new(0., 15.).unwrap(),
            }
        };
        let co = Coedge {
            edge: EdgeId(0),
            reversed: true,
        };
        let test = |t| nested(&ellipse(2., false), true, &[t], &[co], 1e-8);
        assert!(test(loop_curve(1.)));
        assert!(!test(loop_curve(3.)));
        let c = loop_curve(1.);
        assert!(!nested(
            &ellipse(2., true),
            true,
            core::slice::from_ref(&c),
            &[co],
            1e-8
        ));
        assert!(!nested(
            &ellipse(2., false),
            true,
            &[c.clone(), c],
            &[co, co],
            1e-8
        ));
    }

    #[test]
    fn an_arc_and_a_radial_line_can_bound_a_loop_outside_a_hole() {
        let line = |start, end| TrimCurve::Line { start, end };
        let arc = TrimCurve::Harmonic {
            origin: [0.; 2],
            linear: [0.; 2],
            cosine: [3., 0.],
            sine: [0., 3.],
            range: ParameterRange::new(0., PI / 2.).unwrap(),
        };
        let mut curves = vec![line([2.5, 0.], [3., 0.]), arc];
        let mut start = [0., 3.];
        for i in 3..=8 {
            let t = PI * f64::from(i) / 4.;
            let end = if i == 8 {
                [2.5, 0.]
            } else {
                [3. * libm::cos(t), 3. * libm::sin(t)]
            };
            curves.push(line(start, end));
            start = end;
        }
        let uses = vec![
            Coedge {
                edge: EdgeId(0),
                reversed: false
            };
            curves.len()
        ];
        assert!(nested(&ellipse(1., true), false, &curves, &uses, 1e-8));
        assert!(!nested(&ellipse(2.6, true), false, &curves, &uses, 1e-8));
    }
}
