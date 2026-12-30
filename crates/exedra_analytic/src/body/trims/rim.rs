// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Monotone angular projections of bounded spatial splines.

use super::{Curve, ParameterRange, Surface, TrimCurve};
use crate::geometry::{Nurbs, SourceBudget};
use alloc::boxed::Box;
use core::f64::consts::TAU;
use exedra_curves::enclosure::{
    AngularDirection, EnclosureScratch, PreparedNurbsEnclosure, SourceRange,
};
use exedra_math::Placement3;

/// A spline projected onto a cylinder or cone in its original parameter.
///
/// Construct with [`TrimCurve::from_revolved_nurbs`]. The private proof
/// data binds this projection to its source, frame and support dimensions.
/// Moving it to a different edge or surface requires a fresh projection.
#[derive(Clone, Debug, PartialEq)]
pub struct ProjectedRim {
    // The chart uses the adjusted net throughout, including all bounds.
    // Keep the displaced controls for exact binding to the original edge.
    original_ends: Option<[[f64; 3]; 2]>,
    source: Nurbs,
    range: ParameterRange,
    frame: Placement3,
    radial: [f64; 2],
    angles: [f64; 2],
    centers: [f64; 2],
    height: [f64; 2],
    speed: [f64; 2],
    pub(crate) pitch: Option<[f64; 2]>,
    gap: f64,
    target: f64,
}

fn radial(surface: &Surface) -> Option<[f64; 2]> {
    match surface {
        Surface::Cylinder(c) => Some([c.radius(), 0.]),
        Surface::Cone(c) => Some([c.radius(), c.slope()]),
        _ => None,
    }
}

pub(super) fn parameters(point: [f64; 3], frame: Placement3) -> Option<[f64; 2]> {
    // Use precisely the dot products bounded by the radial and angular
    // queries, including axial height for cones (no nearest-point shift).
    let [x, y, z] = super::super::coordinates(frame, point);
    ((x != 0. || y != 0.) && [x, y, z].into_iter().all(f64::is_finite))
        .then(|| [libm::atan2(y, x), z])
}

impl TrimCurve {
    /// Project a full clamped spline onto a cylinder or cone using shared
    /// vertices for its two chart endpoints, in canonical edge order.
    ///
    /// Only the projection uses the replacement controls. The edge stays
    /// unchanged. With the same knots and positive weights the displacement
    /// everywhere is at most the larger endpoint displacement. This cost
    /// and the new radial gap must fit `max_gap` together. Angular order is
    /// proved again on the adjusted curve. The returned trim retains its
    /// binding to the original edge.
    ///
    /// Returns `None` for unclamped or partial curves, invalid endpoints or
    /// any limit of [`Self::from_revolved_nurbs`].
    #[must_use]
    pub fn from_revolved_nurbs_with_vertices(
        surface: &Surface,
        curve: &Curve,
        range: ParameterRange,
        vertices: [[f64; 3]; 2],
        max_gap: f64,
    ) -> Option<Self> {
        use exedra_curves::{NurbsCurve, enclosure::PointEnclosure};
        let Curve::Nurbs(n) = curve else {
            return None;
        };
        let c = n.curve();
        let [lo, hi] = c.domain();
        if range.bounds() != [lo, hi]
            || c.knots()[0] != lo
            || c.knots().last() != Some(&hi)
            || c.points().len() < 2
            || !max_gap.is_finite()
            || max_gap < 0.
        {
            return None;
        }
        let last = c.points().len() - 1;
        let ends = [c.points()[0], c.points()[last]];
        if ends == vertices {
            return Self::from_revolved_nurbs(surface, curve, range, max_gap);
        }
        let mut movement = 0_f64;
        for (p, q) in ends.into_iter().zip(vertices) {
            movement = movement.max(PointEnclosure::point(p).ok()?.distance_bounds(q).ok()?[1]);
        }
        let remaining = (max_gap - movement).next_down();
        if remaining <= 0. {
            return None;
        }
        SourceBudget::default().admit_controls(c.points().len())?;
        let mut controls = c.points().to_vec();
        controls[0] = vertices[0];
        controls[last] = vertices[1];
        let chart = Curve::nurbs(
            NurbsCurve::new(
                c.order(),
                c.knots().to_vec(),
                controls,
                c.weights().map(<[f64]>::to_vec),
            )
            .ok()?,
        )
        .ok()?;
        let mut trim = Self::from_revolved_nurbs(surface, &chart, range, remaining)?;
        let Self::ProjectedRim { rim, .. } = &mut trim else {
            return None;
        };
        rim.original_ends = Some(ends);
        rim.target = max_gap;
        rim.gap = (rim.gap + movement).next_up();
        (trim.correspondence_bound(surface, curve, range)? <= max_gap).then_some(trim)
    }

    /// Project a bounded NURBS edge with strictly monotone angular travel
    /// onto a cylinder or cone. For a full turn or longer sweep, each
    /// half of the active parameter interval must be provably shorter
    /// than one turn. This does not certify a single-cover face domain.
    /// The first angle is principal. Adjust the returned [`Self::ProjectedRim`]'s
    /// `turns` by whole revolutions to join a neighboring chart.
    ///
    /// Evaluates the original spline at each fraction. No sampled fit or
    /// linear interpolation of the angle is used. `max_gap` is in model
    /// units. A successful result checks correspondence at that tolerance,
    /// independently of face closure, winding and rim separation.
    ///
    /// Returns `None` on unsupported geometry, inconclusive bounds, invalid
    /// tolerance or exhaustion of the 65,536 control or 1,000,000 work
    /// limits. For constant angles use [`Self::from_generator_nurbs`].
    #[must_use]
    pub fn from_revolved_nurbs(
        surface: &Surface,
        curve: &Curve,
        range: ParameterRange,
        max_gap: f64,
    ) -> Option<Self> {
        let Curve::Nurbs(n) = curve else { return None };
        if !max_gap.is_finite() || max_gap < 0. {
            return None;
        }
        let [radius, slope] = radial(surface)?;
        let frame = surface.frame();
        let mut budget = SourceBudget::default();
        let source = PreparedNurbsEnclosure::prepare(
            n.curve().view(),
            SourceRange {
                parameters: range.bounds(),
                reversed: false,
            },
            budget.source(curve)?,
        )
        .ok()?;
        let mut scratch = EnclosureScratch::new(source.order()).ok()?;
        let mut admit = || budget.enclosure();
        let travel = source
            .angular_traversal(frame, &mut scratch, &mut admit)
            .ok()??;
        if travel.complete_turns.is_some_and(|count| count > 1) {
            return None;
        }
        let gap = source
            .refined_radial_gap_upper(frame, radius, slope, max_gap, &mut scratch, &mut admit)
            .ok()?;
        if gap > max_gap {
            return None;
        }
        let mut height = source
            .project(
                [0., 1.],
                frame.rows.map(|r| r[3]),
                frame.rows.map(|r| r[2]),
                &mut scratch,
                &mut admit,
            )
            .ok()?
            .bounds();
        // For the checked rigid frame, ||A^T|| < 1 + 8e-12 by the row
        // sums of A^T A. The radial gap includes frame residual plus
        // stretch times local radial error, with stretch > 1/2.
        let h = if slope < 0. { height[1] } else { height[0] };
        let minimum = (radius + (slope * h).next_down()).next_down();
        let rho = (minimum - 2. * gap).next_down();
        if rho <= 0. || !rho.is_finite() {
            return None;
        }
        let speed = (source.speed_upper(admit).ok()? * (1. + 8e-12)).next_up();
        let speed = [(speed / rho).next_up(), speed];
        if !speed.into_iter().all(f64::is_finite) {
            return None;
        }
        let [a, b] = range
            .bounds()
            .map(|t| parameters(n.curve().view().evaluate(t), frame));
        let [start, z0] = a?;
        let [principal, z1] = b?;
        let shift = |from: f64, to: f64| match travel.direction {
            AngularDirection::Increasing if to < from => TAU,
            AngularDirection::Decreasing if to > from => -TAU,
            _ => 0.,
        };
        let mut end = principal + shift(start, principal);
        let scale = frame
            .rows
            .map(|r| r[3])
            .into_iter()
            .chain(n.curve().points().iter().flatten().copied())
            .map(f64::abs)
            .fold(rho, f64::max);
        let guard = 1024. * f64::EPSILON * (scale / rho) * f64::from(n.curve().order());
        let sweep = (end - start).abs();
        let centers = if travel.complete_turns == Some(0) && sweep > guard && TAU - sweep > guard {
            [(start + end) * 0.5; 2]
        } else {
            // Near the cut, the endpoint rays alone cannot distinguish
            // a tiny arc from a whole revolution. Prove the two halves
            // separately in the original parameter, retaining one edge.
            let [lo, hi] = range.bounds();
            let mid = lo.midpoint(hi);
            for parameters in [[lo, mid], [mid, hi]] {
                let half = PreparedNurbsEnclosure::prepare(
                    n.curve().view(),
                    SourceRange {
                        parameters,
                        reversed: false,
                    },
                    budget.source(curve)?,
                )
                .ok()?;
                let part = half
                    .angular_traversal(frame, &mut scratch, || budget.enclosure())
                    .ok()??;
                if part.direction != travel.direction || part.complete_turns != Some(0) {
                    return None;
                }
            }
            let pivot = parameters(n.curve().view().evaluate(mid), frame)?[0];
            let first = shift(start, pivot);
            let second = shift(pivot, principal);
            let middle = pivot + first;
            end = principal + (first + second);
            for delta in [(middle - start).abs(), (end - middle).abs()] {
                if delta <= guard || TAU - delta <= guard {
                    return None;
                }
            }
            [start.midpoint(middle), middle.midpoint(end)]
        };
        // Optional graph evidence consumes only leftover projection work.
        let pitch = source
            .axial_slope_bounds(frame, &mut scratch, || budget.enclosure())
            .ok()
            .flatten();
        // A cone section can bow between equal-height ends. If a
        // control extends past them, try one subdivision before using
        // the full hull. Keep the coarse bound on budget exhaustion.
        if slope != 0.
            && (height[0] < z0.min(z1) - guard * rho || height[1] > z0.max(z1) + guard * rho)
        {
            let mut bound = |part| {
                source
                    .project(
                        part,
                        frame.rows.map(|r| r[3]),
                        frame.rows.map(|r| r[2]),
                        &mut scratch,
                        || budget.enclosure(),
                    )
                    .ok()
                    .map(|v| v.bounds())
            };
            if let (Some(l), Some(r)) = (bound([0., 0.5]), bound([0.5, 1.])) {
                height = [height[0].max(l[0].min(r[0])), height[1].min(l[1].max(r[1]))];
            }
        }
        let trim = Self::ProjectedRim {
            rim: Box::new(ProjectedRim {
                original_ends: None,
                source: n.clone(),
                range,
                frame,
                radial: [radius, slope],
                angles: [start, end],
                centers,
                pitch,
                height,
                speed,
                gap,
                target: max_gap,
            }),
            turns: 0,
        };
        (trim.correspondence_bound(surface, curve, range)? <= max_gap).then_some(trim)
    }
}

impl ProjectedRim {
    pub(crate) fn chart_source(&self) -> (&exedra_curves::NurbsCurve<3>, ParameterRange) {
        (self.source.curve(), self.range)
    }

    /// Requested model-space tolerance used when deriving the projection.
    /// Replay this value when rebuilding the same chart from its edge.
    #[must_use]
    pub const fn target(&self) -> f64 {
        self.target
    }

    /// Replacement endpoint controls for replaying a shared-vertex
    /// projection. Ordinary projections return `None`.
    #[must_use]
    pub fn chart_vertices(&self) -> Option<[[f64; 3]; 2]> {
        self.original_ends?;
        let p = self.source.curve().points();
        Some([p[0], p[p.len() - 1]])
    }

    fn matches_source(&self, n: &Nurbs) -> bool {
        let Some(ends) = self.original_ends else {
            return &self.source == n;
        };
        let (a, b) = (self.source.curve(), n.curve());
        let last = a.points().len() - 1;
        a.order() == b.order()
            && a.knots() == b.knots()
            && a.weights() == b.weights()
            && a.points().len() == b.points().len()
            && [b.points()[0], b.points()[last]] == ends
            && a.points()[1..last] == b.points()[1..last]
    }

    pub(super) fn gap(&self, surface: &Surface, n: &Nurbs, range: ParameterRange) -> Option<f64> {
        (self.frame == surface.frame()
            && self.radial == radial(surface)?
            && self.range == range
            && self.matches_source(n))
        .then_some(self.gap)
    }

    pub(super) fn evaluate(&self, fraction: f64, turns: i32) -> Option<[f64; 2]> {
        let t = self.range.at(fraction)?;
        let [u, v] = parameters(self.source.curve().view().evaluate(t), self.frame)?;
        // Each half stays within pi of its own center. Select by
        // parameter so evaluation never depends on a previous query.
        let [lo, hi] = self.range.bounds();
        let middle = self.centers[usize::from(t > lo.midpoint(hi))];
        let angle = u + TAU * libm::round((middle - u) / TAU);
        Some([angle + f64::from(turns) * TAU, v])
    }

    pub(super) fn bounds(&self, turns: i32) -> [[f64; 2]; 2] {
        let [a, b] = self.angles.map(|u| u + f64::from(turns) * TAU);
        [[a.min(b), a.max(b)], self.height]
    }

    // Full clamped curves interpolate their end controls. Bound projection
    // error at control scale, including cancellation in the local frame.
    fn clamped_controls(&self) -> Option<(&[[f64; 3]], f64)> {
        let curve = self.source.curve();
        let [a, b] = curve.domain();
        let points = curve.points();
        if curve.knots()[0] != a
            || curve.knots().last() != Some(&b)
            || self.range.bounds() != [a, b]
        {
            return None;
        }
        let scale = self
            .frame
            .rows
            .iter()
            .map(|r| r[3])
            .chain(points.iter().flatten().copied())
            .map(f64::abs)
            .fold(1., f64::max);
        let guard = 256. * f64::EPSILON * scale;
        Some((points, guard))
    }

    // A full clamped span has positive rational Bernstein fractions
    // throughout its open interval.
    fn bezier_heights(&self) -> Option<(&[[f64; 3]], f64)> {
        let data = self.clamped_controls()?;
        (data.0.len() == self.source.curve().order() as usize).then_some(data)
    }

    // Enclose the graph between two parallel lines through its endpoints.
    // Measured from either end, with W the total rational basis weight
    // away from that control, height changes by at least W * min_rise.
    // Radial displacement is at most W * max_travel. For a sub-half-turn
    // the absolute angle is at most pi * displacement / starting radius
    // (use sin(theta) through pi/2, then displacement >= radius).
    pub(crate) fn height_inset(&self, gap: f64) -> Option<f64> {
        let (points, guard) = self.clamped_controls()?;
        let width = (self.angles[1] - self.angles[0]).abs();
        if !(gap < width && width < core::f64::consts::PI - gap) {
            return None;
        }
        let local = |p| super::super::coordinates(self.frame, p);
        let last = points.len() - 1;
        let mut inset = f64::INFINITY;
        for i in [0, last] {
            let [x, y, z] = local(points[i]);
            let radius = libm::hypot(x, y) - 2. * guard;
            let sign = (local(points[last - i])[2] - z).signum();
            let mut rise = f64::INFINITY;
            let mut travel = 0_f64;
            for (j, &p) in points.iter().enumerate() {
                if j == i {
                    continue;
                }
                let [u, v, h] = local(p);
                rise = rise.min(sign * (h - z) - 2. * guard);
                travel = travel.max(libm::hypot(u - x, v - y) + 4. * guard);
            }
            // Leave slack in both projections and when forming the
            // two other corners of the enclosing parallelogram.
            if !(radius > guard && rise > gap && travel.is_finite()) {
                return None;
            }
            inset = inset.min(rise * (0.125 * width * radius / travel).min(0.25));
        }
        (inset > gap && inset.is_finite()).then_some(inset)
    }

    // All controls must be on the same side of a horizontal chord,
    // with at least one strictly off it. Allow tangency only when a
    // control shares every height-bearing coordinate with a chord end.
    pub(crate) fn level_side(&self, level: f64, margin: f64) -> Option<f64> {
        let (points, guard) = self.bezier_heights()?;
        let height = |p| super::super::coordinates(self.frame, p)[2];
        let ends = [points[0], *points.last()?];
        let mut side = None;
        for &p in points {
            let delta = height(p) - level;
            if delta == 0.
                && ends.iter().any(|&q| {
                    height(q) == level
                        && (0..3).all(|i| self.frame.rows[i][2] == 0. || p[i] == q[i])
                })
            {
                continue;
            }
            if !delta.is_finite()
                || delta.abs() <= guard + margin
                || side.is_some_and(|s| s != delta.signum())
            {
                return None;
            }
            side = Some(delta.signum());
        }
        side
    }

    // Sign of height above the chord at equal angle, for the whole
    // open interval. Only a single clamped quadratic is handled here.
    pub(crate) fn chord_side(&self, margin: f64) -> Option<f64> {
        let (points, guard) = self.bezier_heights()?;
        if points.len() != 3 {
            return None;
        }
        let [start, end] = self.angles;
        let span = (end - start).abs();
        if !(margin < span && span < TAU - margin) {
            return None;
        }
        let z = |i: usize| super::super::coordinates(self.frame, points[i])[2];
        let lift = z(1) - z(0);
        let drift = (z(2) - z(0)).abs();
        let weights = self.source.curve().weights().unwrap_or(&[1.; 3]);
        let hi = weights.iter().copied().fold(0., f64::max);
        let lo = weights.iter().copied().fold(hi, f64::min);
        // For Bernstein fractions B_i and normalized angular progress f,
        // height above the chord is B1*lift + (B2-f)*(z2-z0).
        // Divide by m=min(t,1-t)>0. B1/m >= w1/max(w).
        // Measured from the nearer end, B2 (or 1-B2) is bounded by
        // 2*m*max(w)/min(w), and f (or 1-f) by m*speed/span.
        // The projection already guards both angle endpoints against
        // roundoff. Use half the reported sweep as a lower bound.
        let speed = self.speed[0] / (0.5 * span);
        let loss = (drift + guard) * (2. * hi / lo).max(speed);
        let gain = (lift.abs() - guard) * (weights[1] / hi);
        (gain.is_finite() && gain > loss + margin).then_some(lift.signum())
    }

    pub(super) fn speed(&self) -> [f64; 2] {
        self.speed
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use alloc::vec;
    use core::f64::consts::{FRAC_1_SQRT_2, PI};
    use exedra_curves::NurbsCurve;
    use exedra_math::{norm, sub};

    fn quarter(frame: Placement3, height: f64, reverse: bool) -> Curve {
        let mut controls =
            [[2., 0., 0.], [2., 2., height], [0., 2., 0.]].map(|p| frame.transform_point(p));
        if reverse {
            controls.reverse();
        }
        Curve::nurbs(
            NurbsCurve::new(
                3,
                vec![0., 0., 0., 1., 1., 1.],
                controls.to_vec(),
                Some(vec![1., FRAC_1_SQRT_2, 1.]),
            )
            .unwrap(),
        )
        .unwrap()
    }

    #[test]
    fn shared_vertex_projection_pays_for_control_motion_and_stays_bound_to_the_edge() {
        let frame = Placement3::IDENTITY;
        let surface = Surface::cylinder(frame, 2.).unwrap();
        let curve = quarter(frame, 0.5, false);
        let vertices = [[2., 0., 1e-6], [0., 2., -1e-6]];
        let project = |range, tol| {
            TrimCurve::from_revolved_nurbs_with_vertices(&surface, &curve, range, vertices, tol)
        };
        let unit = ParameterRange::UNIT;
        assert!(project(unit, 5e-7).is_none());
        assert!(project(ParameterRange::new(0., 0.5).unwrap(), 1e-4).is_none());
        let trim = project(unit, 2e-6).unwrap();
        let bound = trim.correspondence_bound(&surface, &curve, unit).unwrap();
        assert!((1e-6..=2e-6).contains(&bound));
        for (i, t) in [0., 1.].into_iter().enumerate() {
            assert_eq!(trim.evaluate(t).unwrap()[1], vertices[i][2]);
        }
        for i in 0..=64 {
            let t = f64::from(i) / 64.;
            let a = surface.evaluate(trim.evaluate(t).unwrap()).unwrap().point;
            let b = curve.evaluate(t).unwrap().point;
            assert!(norm(sub(a, b)) <= bound);
        }
        for different in [quarter(frame, 0.6, false), quarter(frame, 0.5, true)] {
            assert_eq!(trim.correspondence_bound(&surface, &different, unit), None);
        }
    }

    #[test]
    fn projected_angle_tracks_source_speed_across_the_cut_in_either_direction() {
        let a = FRAC_1_SQRT_2;
        let rotated = Placement3::from_axes([-a, a, 0.], [-a, -a, 0.], [0., 0., 1.], [0.; 3]);
        let surface = Surface::cylinder(Placement3::IDENTITY, 2.).unwrap();
        for reverse in [false, true] {
            let source = quarter(rotated, 1., reverse);
            let range = ParameterRange::new(0.1, 0.9).unwrap();
            let mut trim = TrimCurve::from_revolved_nurbs(&surface, &source, range, 1e-9).unwrap();
            let mid = trim.evaluate(0.5).unwrap();
            assert!((mid[0] - if reverse { -PI } else { PI }).abs() < 1e-14);
            assert!((mid[1] - (libm::sqrt(2.) - 1.)).abs() < 1e-14);
            let [u, v] = trim.bounds().unwrap();
            assert!(u[1] - u[0] < PI && v[1] >= mid[1]);
            let [du, dv] = trim.derivative_bounds();
            let mut prev = trim.evaluate(0.).unwrap();
            for i in 1..=100 {
                let t = f64::from(i) / 100.;
                let uv = trim.evaluate(t).unwrap();
                assert_eq!(uv[0] < prev[0], reverse);
                assert!((uv[0] - prev[0]).abs() <= du / 100.);
                assert!((uv[1] - prev[1]).abs() <= dv / 100.);
                let point = source.evaluate(range.at(t).unwrap()).unwrap().point;
                assert!(norm(sub(surface.evaluate(uv).unwrap().point, point)) < 1e-13);
                prev = uv;
            }
            let TrimCurve::ProjectedRim { turns, .. } = &mut trim else {
                unreachable!()
            };
            *turns = -1;
            assert_eq!(trim.evaluate(0.5).unwrap()[0], mid[0] - TAU);
            assert!(trim.correspondence_bound(&surface, &source, range).unwrap() < 1e-9);
            assert_eq!(
                trim.correspondence_bound(&surface, &quarter(rotated, 0., reverse), range),
                None
            );
            assert_eq!(
                trim.correspondence_bound(&surface, &source, ParameterRange::UNIT),
                None
            );
        }
    }

    #[test]
    fn a_rising_rim_can_return_to_its_starting_ray_without_losing_a_turn() {
        let surface = Surface::cylinder(Placement3::IDENTITY, 1.).unwrap();
        let source = |quarters: usize, sign: f64| {
            // Unequal knot spans put the half-parameter cut inside a quadrant.
            let ring = [
                [1., 0.],
                [1., 1.],
                [0., 1.],
                [-1., 1.],
                [-1., 0.],
                [-1., -1.],
                [0., -1.],
                [1., -1.],
            ];
            let mut points = vec![];
            let mut weights = vec![];
            let mut knots = vec![0.; 3];
            for i in 0..=2 * quarters {
                let [x, y] = ring[i % 8];
                points.push([x, y * sign, i as f64 / 8.]);
                weights.push(if i % 2 == 0 { 1. } else { FRAC_1_SQRT_2 });
            }
            for i in 1..=quarters {
                knots.extend([(i * i) as f64; 2]);
            }
            let last = (quarters * quarters) as f64;
            knots.push(last);
            let curve =
                Curve::nurbs(NurbsCurve::new(3, knots, points, Some(weights)).unwrap()).unwrap();
            (curve, ParameterRange::new(0., last).unwrap())
        };
        for sign in [-1., 1.] {
            for quarters in [4, 5, 8] {
                let (curve, range) = source(quarters, sign);
                let rim = TrimCurve::from_revolved_nurbs(&surface, &curve, range, 1e-8);
                if quarters == 8 {
                    assert!(rim.is_none());
                    continue;
                }
                let trim = rim.unwrap();
                let stop = sign * quarters as f64 * PI / 2.;
                let last = trim.evaluate(1.).unwrap();
                assert!((last[0] - stop).abs() < 1e-12);
                assert_eq!(trim.evaluate(0.).unwrap(), [0., 0.]);
                let mut previous = last[0];
                for j in (0..256).rev() {
                    let s = f64::from(j) / 256.;
                    let uv = trim.evaluate(s).unwrap();
                    assert!(sign * (previous - uv[0]) > 0.);
                    previous = uv[0];
                    let native = curve.evaluate(range.at(s).unwrap()).unwrap().point;
                    let lifted = surface.evaluate(uv).unwrap().point;
                    assert!(norm(sub(native, lifted)) < 1e-12);
                }
            }
        }
    }

    #[test]
    fn cone_height_bounds_include_the_bow_but_exclude_the_outer_control() {
        let frame = Placement3::IDENTITY;
        let cone = Surface::cone(frame, 2., 0.1).unwrap();
        let c = quarter(frame, 0.1, false);
        let trim = TrimCurve::from_revolved_nurbs(&cone, &c, ParameterRange::UNIT, 0.02).unwrap();
        let [lo, hi] = trim.bounds().unwrap()[1];
        assert!(lo <= 0. && hi < 0.05);
        assert!(hi >= trim.evaluate(0.5).unwrap()[1]);
    }

    #[test]
    fn a_cone_parallel_keeps_axial_height_and_rejects_a_bowed_interior() {
        let frame = Placement3::rotate_y_then_translate(0.5, 2., 0., 3.);
        let cone = Surface::cone(frame, 2., -0.5).unwrap();
        let arc = quarter(frame, 0., false);
        let project =
            |curve| TrimCurve::from_revolved_nurbs(&cone, curve, ParameterRange::UNIT, 1e-9);
        let trim = project(&arc).unwrap();
        assert!(trim.evaluate(0.35).unwrap()[1].abs() < 1e-14);
        assert!(project(&quarter(frame, 0.1, false)).is_none());
        assert_eq!(
            trim.correspondence_bound(
                &Surface::cylinder(frame, 2.).unwrap(),
                &arc,
                ParameterRange::UNIT
            ),
            None
        );
    }
}
