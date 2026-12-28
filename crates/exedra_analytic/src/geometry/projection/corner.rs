// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Bound contact at one vertex or along a segment using convex enclosures of the two outlines.

use super::{Axis, Range, enclosure_dot, norm_upper};
use crate::geometry::{Curve, Line, ParameterRange, enclosure::unit_angle};
use alloc::vec::Vec;
use exedra_math::{add, cross, dot, normalize, scale, sub};

#[derive(Debug)]
struct Control {
    offset: Axis,
    error: f64,
    length: f64,
}

#[derive(Debug, Default)]
pub(crate) struct ContactBound {
    controls: Vec<Control>,
    anchor: Axis,
    segment: Option<(Line, ParameterRange)>,
}

impl ContactBound {
    pub(crate) fn begin(&mut self, anchor: Axis, segment: Option<(&Line, ParameterRange)>) {
        self.controls.clear();
        self.anchor = anchor;
        self.segment = segment.map(|(line, range)| (line.clone(), range));
    }

    // Distance is convex for both a point and a closed segment. Any
    // parameter inside the segment gives a safe upper bound. Rounding
    // the projection can only make the bound looser.
    fn distance(&self, offset: Axis) -> Option<f64> {
        let Some((line, range)) = &self.segment else {
            return if offset == [0.; 3] {
                Some(0.)
            } else {
                norm_upper(offset.map(Range::exact))
            };
        };
        let d = line.direction();
        let delta = sub(self.anchor, line.origin());
        let [lo, hi] = range.bounds();
        let t = (dot(add(offset, delta), d) / dot(d, d)).clamp(lo, hi);
        if !t.is_finite() {
            return None;
        }
        let residual: [Range; 3] = core::array::from_fn(|i| {
            Range::exact(self.anchor[i])
                .sub(Range::exact(line.origin()[i]))
                .add(Range::exact(offset[i]))
                .sub(Range::exact(t).mul(Range::exact(d[i])))
        });
        norm_upper(residual).or_else(|| {
            let l1 = residual
                .into_iter()
                .fold(0., |s, r| (s + r.magnitude()).next_up());
            l1.is_finite().then_some(l1)
        })
    }

    // Use opposite signs for the two faces, so both must project
    // positively on the same test direction. Keep the arithmetic error
    // and the correspondence error on each control.
    pub(crate) fn push(
        &mut self,
        curve: &Curve,
        range: ParameterRange,
        reverse: bool,
        error: f64,
    ) -> Option<()> {
        let mut control = |p: [Range; 3]| {
            let mut offset = [0.; 3];
            let mut radius = Range::exact(error);
            for i in 0..3 {
                let d = p[i].sub(Range::exact(self.anchor[i]));
                let v = d.lo.midpoint(d.hi);
                offset[i] = v;
                radius = radius.add(Range::exact(d.sub(Range::exact(v)).magnitude()));
            }
            let length = self.distance(offset)?;
            self.controls.push(Control {
                offset: if reverse { scale(offset, -1.) } else { offset },
                error: radius.hi,
                length,
            });
            Some(())
        };
        let (frame, a, b) = match curve {
            Curve::Line(l) => {
                for t in range.bounds() {
                    control(core::array::from_fn(|i| {
                        Range::exact(l.origin()[i])
                            .add(Range::exact(t).mul(Range::exact(l.direction()[i])))
                    }))?;
                }
                return Some(());
            }
            Curve::Nurbs(n) => {
                for &p in n.curve().points() {
                    control(p.map(Range::exact))?;
                }
                return Some(());
            }
            Curve::Circle(c) => (c.frame(), c.radius(), c.radius()),
            Curve::Ellipse(e) => (e.frame(), e.semi_major(), e.semi_minor()),
        };
        // For a minor arc, use the triangle formed by its endpoints
        // and their tangent intersection. Affine maps preserve containment.
        let mut arc = |[lo, hi]: [f64; 2]| {
            if (hi - lo).next_up() >= core::f64::consts::PI.next_down() {
                return None;
            }
            let [p, q] = [unit_angle(lo)?, unit_angle(hi)?];
            let denom = Range::exact(1.).add(p[0].mul(q[0])).add(p[1].mul(q[1]));
            if denom.lo <= 0. {
                return None;
            }
            let middle = [p[0].add(q[0]).div(denom)?, p[1].add(q[1]).div(denom)?];
            for [x, y] in [p, middle, q] {
                control(frame.rows.map(|r| {
                    Range::exact(r[3])
                        .add(Range::exact(r[0]).mul(Range::exact(a)).mul(x))
                        .add(Range::exact(r[1]).mul(Range::exact(b)).mul(y))
                }))?;
            }
            Some(())
        };
        let [lo, hi] = range.bounds();
        if range.span() <= core::f64::consts::FRAC_PI_2 {
            return arc([lo, hi]);
        }
        let mid = lo.midpoint(hi);
        for [u, v] in [[lo, mid], [mid, hi]] {
            let m = u.midpoint(v);
            arc([u, m])?;
            arc([m, v])?;
        }
        Some(())
    }

    // Look for a hemisphere containing all directions away from the
    // target. For a line, search in the perpendicular plane. Only the
    // search uses this projection. Keep up to three rays on the cap rim.
    // At each step refit the cap to those and the worst new direction.
    // This search only proposes an axis. Recheck every control below.
    fn direction(&self, gap: f64) -> Option<Axis> {
        let axis = match &self.segment {
            Some((line, _)) => Some(normalize(line.direction())?),
            None => None,
        };
        let rays = || {
            self.controls
                .iter()
                .filter(|p| p.length > gap)
                .filter_map(|p| match axis {
                    None => Some(scale(p.offset, 1. / p.length)),
                    Some(v) => normalize(sub(p.offset, scale(v, dot(p.offset, v)))),
                })
        };
        let mut n = rays().next()?;
        let mut rim = [n; 3];
        for _ in 0..32 {
            let w = rays().min_by(|&a, &b| dot(n, a).total_cmp(&dot(n, b)))?;
            if dot(n, w) > 0.5 * dot(n, rim[0]) {
                return Some(n);
            }
            // Two unit rays give a bisector. Three give the normal
            // to their triangle. Orient each candidate toward w.
            let mut best = None;
            let mut margin = 0.;
            let mut consider = |axis: Axis, a, b| {
                let Some(mut axis) = normalize(axis) else {
                    return;
                };
                if dot(axis, w) < 0. {
                    axis = scale(axis, -1.);
                }
                let score = rim.iter().fold(dot(axis, w), |m, &r| m.min(dot(axis, r)));
                if score > margin {
                    margin = score;
                    best = Some((axis, [w, a, b]));
                }
            };
            for (i, &a) in rim.iter().enumerate() {
                consider(add(w, a), a, a);
                for &b in &rim[..i] {
                    consider(cross(sub(a, w), sub(b, w)), a, b);
                }
            }
            (n, rim) = best?;
        }
        None
    }

    // For every signed displacement d from the common anchor, prove
    // n·d >= k (distance to the target - gap) for one k > 0. The inequality
    // survives convex combinations and includes the full error ball.
    // At a common point the two signed displacements cancel.
    // Each control gives one linear constraint on k. Intersect all
    // admissible intervals, rounding inwards to obtain a witness.
    pub(crate) fn isolated(&self, gap: f64) -> Option<()> {
        let n = self.direction(gap)?.map(Range::exact);
        let length = Range::exact(norm_upper(n)?);
        let (mut lo, mut hi) = (0_f64, f64::INFINITY);
        for p in &self.controls {
            let error = Range::exact(p.error);
            let advance = enclosure_dot(p.offset.map(Range::exact), n)
                .sub(length.mul(error))
                .lo;
            let reach = Range::exact(p.length).add(error).sub(Range::exact(gap)).hi;
            if !reach.is_finite() || !advance.is_finite() {
                return None;
            }
            if reach > 0. {
                hi = hi.min((advance / reach).next_down());
            } else if reach < 0. {
                lo = lo.max((advance / reach).next_up());
            } else if advance < 0. {
                return None;
            }
        }
        (lo.is_finite() && hi > 0. && lo <= hi).then_some(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry::NurbsCurve;
    use alloc::vec;
    use core::f64::consts::{FRAC_PI_2, PI};
    use exedra_math::Placement3;

    #[test]
    fn a_line_contact_must_fit_between_both_ends_of_the_actual_segment() {
        // The contact runs from x=0 to x=2. Reverse the source and
        // place the line origin away from the bounded part.
        let Curve::Line(line) = Curve::line([4., 0., 0.], [-2., 0., 0.]).unwrap() else {
            unreachable!()
        };
        let mut q = ContactBound::default();
        for (lo, hi, expected) in [(1., 2., true), (1.1, 2., false), (1., 1.9, false)] {
            q.begin(
                [2., 0., 0.],
                Some((&line, ParameterRange::new(lo, hi).unwrap())),
            );
            for (i, dir) in [[0., 1., 0.], [0., 0., 1.]].into_iter().enumerate() {
                for x in [0., 2.] {
                    let side = Curve::line([x, 0., 0.], dir).unwrap();
                    q.push(&side, ParameterRange::UNIT, i == 1, 0.).unwrap();
                }
            }
            assert_eq!(q.isolated(1e-8).is_some(), expected);
        }
    }

    #[test]
    fn an_arc_can_return_to_the_same_diameter() {
        let vertex = [1., 0., 0.];
        let diameter = Curve::line(vertex, [-2., 0., 0.]).unwrap();
        let circle = Curve::circle(Placement3::IDENTITY, 1.).unwrap();
        let mut q = ContactBound::default();
        for (sweep, expected) in [(FRAC_PI_2, true), (1.5 * PI, false)] {
            q.begin(vertex, None);
            q.push(&diameter, ParameterRange::UNIT, false, 0.).unwrap();
            q.push(&circle, ParameterRange::new(0., sweep).unwrap(), true, 0.)
                .unwrap();
            assert_eq!(q.isolated(1e-8).is_some(), expected);
        }
    }

    #[test]
    fn a_bowed_spline_can_cross_the_line_again_between_its_ends() {
        let line = Curve::line([0.; 3], [0., 1., 0.]).unwrap();
        for (x, expected) in [(1., true), (-1., false)] {
            let spline = Curve::nurbs(
                NurbsCurve::new(
                    3,
                    vec![0., 0., 0., 1., 1., 1.],
                    vec![[0.; 3], [x, 0.5, 0.], [1., 1., 0.]],
                    Some(vec![1., 2., 1.]),
                )
                .unwrap(),
            )
            .unwrap();
            let mut q = ContactBound::default();
            q.push(&line, ParameterRange::UNIT, false, 0.).unwrap();
            q.push(&spline, ParameterRange::UNIT, true, 0.).unwrap();
            assert_eq!(q.isolated(1e-8).is_some(), expected);
        }
    }

    #[test]
    fn the_trim_error_must_fit_after_projection() {
        let gap = 1e-6;
        let lines = [[1., 0., 0.], [0., 1., 0.]].map(|d| Curve::line([0.; 3], d).unwrap());
        for (error, expected) in [(0.1 * gap, true), (0.8 * gap, false)] {
            let mut q = ContactBound::default();
            for (i, line) in lines.iter().enumerate() {
                q.push(line, ParameterRange::UNIT, i == 0, error).unwrap();
            }
            assert_eq!(q.isolated(gap).is_some(), expected);
        }
    }
}
