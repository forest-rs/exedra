// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Sufficient test for one planar outline with lines and short elliptic arcs.
//! A positive-weight rational quadratic lies in its control triangle. Prove
//! those hulls disjoint except at shared ends. Then each arc can be deformed
//! to its chord inside the hull without changing the winding.

use super::{Coedge, TrimCurve, dot, minimum_scale, norm, sub};
use alloc::vec::Vec;
use exedra_math::predicates::{Orientation, orient2d};

type Point = [f64; 2];

struct Hull {
    start: Point,
    control: Point,
    end: Point,
}

impl Hull {
    fn new(curve: &TrimCurve, reversed: bool, margin: f64) -> Option<Self> {
        let mut start = curve.evaluate(0.)?;
        let mut end = curve.evaluate(1.)?;
        if reversed {
            core::mem::swap(&mut start, &mut end);
        }
        let control = match *curve {
            TrimCurve::Line { .. } => curve.evaluate(0.5)?,
            TrimCurve::Harmonic {
                origin,
                linear,
                cosine,
                sine,
                range,
            } if linear == [0.; 2] => {
                // The two endpoint tangents meet at the mid-angle point
                // scaled about the center by sec(half sweep). Restrict the
                // weight away from zero to keep the roundoff bound small.
                let half = range.span() * 0.5;
                let weight = libm::cos(half);
                if half >= core::f64::consts::FRAC_PI_2
                    || weight < 0.125
                    || minimum_scale(cosine, sine) <= margin
                {
                    return None;
                }
                let mid = curve.evaluate(0.5)?;
                core::array::from_fn(|i| origin[i] + (mid[i] - origin[i]) / weight)
            }
            _ => return None,
        };
        let hull = Self {
            start,
            control,
            end,
        };
        // Strictly increasing projection also rules out a folded segment
        // throughout the deformation to its chord.
        let axis = hull.direction()?;
        (dot(sub(control, start), axis) > margin && dot(sub(end, control), axis) > margin)
            .then_some(hull)
    }

    fn direction(&self) -> Option<Point> {
        let d = sub(self.end, self.start);
        let length = norm(d);
        (length > 0. && length.is_finite()).then(|| d.map(|x| x / length))
    }

    fn meets_only_at_end(&self, next: &Self, margin: f64) -> bool {
        if self.end != next.start {
            return false;
        }
        // Look for a line through the join with the remaining hull
        // vertices strictly on opposite sides. Reflect the incoming
        // vectors so all four directions must fit in one open half-plane.
        // If they do, the two extreme rays have a separating bisector.
        let rays = [
            sub(self.end, self.control),
            sub(next.control, self.end),
            sub(self.end, self.start),
            sub(next.end, self.end),
        ];
        let unit = rays.map(|r| {
            let length = norm(r);
            r.map(|x| x / length)
        });
        unit.iter().enumerate().any(|(i, a)| {
            unit[i + 1..].iter().any(|b| {
                let axis = [a[0] + b[0], a[1] + b[1]];
                rays.iter().all(|&v| dot(v, axis) > 2. * margin)
            })
        })
    }

    fn separated(&self, other: &Self, gap: f64) -> bool {
        let points = |h: &Self| [h.start, h.control, h.end];
        let a = points(self);
        let b = points(other);
        [a, b].into_iter().any(|p| {
            (0..3).any(|i| {
                let [x, y] = sub(p[(i + 1) % 3], p[i]);
                let length = norm([x, y]);
                if !length.is_finite() || length <= gap {
                    return false;
                }
                let axis = [-y / length, x / length];
                let interval = |points: [Point; 3]| {
                    let [x, y, z] = points.map(|q| dot(q, axis));
                    [x.min(y).min(z), x.max(y).max(z)]
                };
                let [lo, hi] = interval(a);
                let [min, max] = interval(b);
                hi + gap < min || max + gap < lo
            })
        })
    }
}

pub(super) struct Outline {
    hulls: Vec<Hull>,
    pub(super) winding: f64,
}

impl Outline {
    pub(super) fn chords(&self) -> Vec<Point> {
        self.hulls.iter().map(|h| h.start).collect()
    }

    // Require the entire filled ellipse to stay outside each control
    // triangle. Straightening the outline then preserves containment.
    pub(super) fn clears_ellipse(
        &self,
        center: Point,
        cosine: Point,
        sine: Point,
        gap: f64,
    ) -> bool {
        self.hulls.iter().all(|h| {
            let p = [h.start, h.control, h.end].map(|q| sub(q, center));
            // An edge normal or a direction to a corner may separate the
            // two sets. Failure to find an axis leaves the result unknown.
            (0..3).any(|i| {
                let [x, y] = sub(p[(i + 1) % 3], p[i]);
                [[-y, x], p[i]].into_iter().any(|axis| {
                    let length = norm(axis);
                    if !length.is_finite() || length <= gap {
                        return false;
                    }
                    let unit = axis.map(|x| x / length);
                    let radius = libm::hypot(dot(unit, cosine), dot(unit, sine));
                    let limit = radius + 2. * gap;
                    let d = p.map(|v| dot(unit, v));
                    d.iter().all(|&t| t > limit) || d.iter().all(|&t| t < -limit)
                })
            })
        })
    }
}

pub(super) fn check(curves: &[TrimCurve], uses: &[Coedge], gap: f64) -> Option<Outline> {
    if curves.len() < 3
        || !curves.iter().any(|c| matches!(c, TrimCurve::Line { .. }))
        || !curves
            .iter()
            .any(|c| matches!(c, TrimCurve::Harmonic { .. }))
    {
        return None;
    }
    // The caller has bounded all chart operands' arithmetic error by
    // gap/4. Leave an extra gap at each nonincident hull pair.
    let hulls = curves
        .iter()
        .zip(uses)
        .map(|(c, u)| Hull::new(c, u.reversed, gap))
        .collect::<Option<Vec<_>>>()?;
    let n = hulls.len();
    for (i, h) in hulls.iter().enumerate() {
        if !h.meets_only_at_end(&hulls[(i + 1) % n], gap) {
            return None;
        }
        for (j, k) in hulls.iter().enumerate().skip(i + 2) {
            if !(i == 0 && j == n - 1) && !h.separated(k, 2. * gap) {
                return None;
            }
        }
    }
    // A simple chord polygon has its winding at its leftmost, lowest corner.
    let i = (0..n).min_by(|&i, &j| {
        let a = hulls[i].start;
        let b = hulls[j].start;
        if a[0] == b[0] {
            a[1].total_cmp(&b[1])
        } else {
            a[0].total_cmp(&b[0])
        }
    })?;
    let winding = match orient2d(hulls[(i + n - 1) % n].start, hulls[i].start, hulls[i].end) {
        Orientation::Ccw => 1.,
        Orientation::Cw => -1.,
        _ => return None,
    };
    Some(Outline { winding, hulls })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{body::EdgeId, geometry::ParameterRange};
    use alloc::vec;

    // Complete an elliptic quadrant with straight segments. Use the exact
    // evaluated endpoints so the test can distinguish a gap from a crossing.
    fn outline(via: &[Point]) -> Vec<TrimCurve> {
        let arc = TrimCurve::Harmonic {
            origin: [0.; 2],
            linear: [0.; 2],
            cosine: [2., 0.],
            sine: [0., 1.],
            range: ParameterRange::new(0., core::f64::consts::FRAC_PI_2).unwrap(),
        };
        let start = arc.evaluate(0.).unwrap();
        let mut last = arc.evaluate(1.).unwrap();
        let mut curves = vec![arc];
        for &end in via.iter().chain([start].iter()) {
            curves.push(TrimCurve::Line { start: last, end });
            last = end;
        }
        curves
    }

    fn check(curves: &[TrimCurve], reversed: bool) -> Option<f64> {
        super::check(
            curves,
            &vec![
                Coedge {
                    edge: EdgeId(0),
                    reversed
                };
                curves.len()
            ],
            1e-8,
        )
        .map(|o| o.winding)
    }

    #[test]
    fn a_clear_chord_can_hide_an_arc_crossing_a_hole() {
        let curves = outline(&[[0., 0.]]);
        let uses = [Coedge {
            edge: EdgeId(0),
            reversed: false,
        }; 3];
        let outer = super::check(&curves, &uses, 1e-8).unwrap();
        let axes = ([0.08, 0.03], [-0.03, 0.08]);
        assert!(outer.clears_ellipse([0.3, 0.3], axes.0, axes.1, 1e-8));
        // The x=1.2 point on the ellipse has y=0.8. Its chord is at y=0.4.
        assert!(!outer.clears_ellipse([1.2, 0.8], axes.0, axes.1, 1e-8));
    }

    #[test]
    fn reversing_the_outline_reverses_the_proved_winding() {
        let mut curves = outline(&[[0., 0.]]);
        assert_eq!(check(&curves, false), Some(1.));
        curves.reverse();
        assert_eq!(check(&curves, true), Some(-1.));
    }

    #[test]
    fn simple_chords_do_not_prove_a_clear_arc() {
        // The segment at y = 0.5 crosses the arc inside its control
        // triangle. The chord polygon alone would be simple.
        let curves = outline(&[
            [-1., 1.],
            [-1., 1.5],
            [1.5, 1.5],
            [1.5, 0.5],
            [2.5, 0.5],
            [2.5, 0.],
        ]);
        assert_eq!(check(&curves, false), None);
        let mut gap = outline(&[[0., 0.]]);
        if let TrimCurve::Line { start, .. } = &mut gap[1] {
            start[0] += 1e-14;
        }
        assert_eq!(check(&gap, false), None);
    }
}
