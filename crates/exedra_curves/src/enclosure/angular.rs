// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Angular order of projected rational Bezier controls.

use super::{
    EnclosureError, EnclosureScratch, I, PreparedNurbsEnclosure, RationalControl, checked,
    projected,
};
use exedra_math::Placement3;

/// Strict direction of the continuous angle in source traversal order.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum AngularDirection {
    /// From positive X towards positive Y.
    Increasing,
    /// From positive Y towards positive X.
    Decreasing,
}

/// Proof about the continuous polar angle, independent of the angle cut.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct AngularTraversal {
    /// Direction along the requested traversal, accounting for reversal.
    pub direction: AngularDirection,
    /// Whole revolutions in the absolute angular travel, or `None` if
    /// ambiguous span endpoints leave several counts possible.
    /// `Some(0)` certifies a strictly sub-turn sweep.
    pub complete_turns: Option<usize>,
}

fn direction(a: [I; 2], b: [I; 2]) -> Result<Option<AngularDirection>, EnclosureError> {
    let det = checked(a[0] * b[1] - a[1] * b[0])?;
    Ok(if det.lo > 0. {
        Some(AngularDirection::Increasing)
    } else if det.hi < 0. {
        Some(AngularDirection::Decreasing)
    } else {
        None
    })
}

impl AngularDirection {
    fn opposite(self) -> Self {
        match self {
            Self::Increasing => Self::Decreasing,
            Self::Decreasing => Self::Increasing,
        }
    }
}

// A single continuous sweep of less than pi in the projected plane.
struct Sweep {
    first: [I; 2],
    last: [I; 2],
    sense: AngularDirection,
}

fn ordered_span(
    controls: &[RationalControl<3>],
    project: impl Fn([I; 3]) -> Result<[I; 2], EnclosureError>,
    admit: &mut impl FnMut() -> bool,
) -> Result<Option<Sweep>, EnclosureError> {
    let mut ray = |control: &RationalControl<3>| {
        if !admit() {
            return Err(EnclosureError::WorkLimit);
        }
        project(control.point)
    };
    // A validated curve has order at least two.
    let first = ray(&controls[0])?;
    let mut last = ray(&controls[1])?;
    let Some(sense) = direction(first, last)? else {
        return Ok(None);
    };
    // Keep the entire control fan in one open semicircle.
    // Ordered adjacent rays then order every pair. In the
    // derivative of polar angle, each pair i < j contributes
    // det(P_i,P_j) times a positive multiple of (j-i).
    for control in &controls[2..] {
        let next = ray(control)?;
        if direction(last, next)? != Some(sense) || direction(first, next)? != Some(sense) {
            return Ok(None);
        }
        last = next;
    }
    Ok(Some(Sweep { first, last, sense }))
}

impl PreparedNurbsEnclosure<'_, 3> {
    /// Bound the slope in a rotated cylinder chart on a continuous spline.
    ///
    /// With U the unwrapped polar angle and V the local axial height,
    /// set X = a U and Y = b V using the two signed scales. Proves that
    /// X+Y increases strictly in increasing source parameter and returns
    /// an upper bound for |d(X-Y)/d(X+Y)|. This permits tangency to either
    /// coordinate axis. It does not check surface distance or select a cut.
    ///
    /// Returns `Ok(None)` on an inconclusive direction, a possible jump,
    /// or a span whose local XY bounds meet the axis. The source reversal
    /// flag does not affect the proof. Uses one scratch row without allocating.
    ///
    /// # Errors
    /// Rejects invalid frames, zero or nonfinite scales, arithmetic limits,
    /// insufficient scratch and exhausted work budgets.
    pub fn cylindrical_graph_slope(
        &self,
        frame: Placement3,
        scales: [f64; 2],
        scratch: &mut EnclosureScratch<3>,
        mut admit: impl FnMut() -> bool,
    ) -> Result<Option<f64>, EnclosureError> {
        if !frame.rows.iter().flatten().all(|v| v.is_finite())
            || !scales.iter().all(|v| v.is_finite() && *v != 0.)
        {
            return Err(EnclosureError::InvalidInput);
        }
        let [a, b] = scales.map(I::p);
        let column = |i: usize| frame.rows.map(|r| r[i]);
        let knots = self.source.curve().knots;
        let mut previous = None;
        let mut bound = Some(0_f64);
        self.visit_spans([0., 1.], scratch, None, &mut admit, |k, s, admit| {
            if knots[k + 1] <= self.range[0] || knots[k] >= self.range[1] || bound.is_none() {
                return Ok(());
            }
            if previous.is_some_and(|j| k - j >= self.order()) {
                bound = None;
                return Ok(());
            }
            previous = Some(k);
            let controls = &mut s.row[..self.order()];
            for c in controls.iter_mut() {
                if !admit() {
                    return Err(EnclosureError::WorkLimit);
                }
                let project = |i| projected(c.point, column(3), column(i));
                c.point = [project(0)?, project(1)?, project(2)?];
            }
            let extent = |i: usize| {
                controls
                    .iter()
                    .fold(controls[0].point[i], |s, c| s.union(c.point[i]))
            };
            let (x, y) = (extent(0), extent(1));
            let rho2 = checked(x.square() + y.square())?;
            if rho2.lo <= 0. {
                bound = None;
                return Ok(());
            }
            // Positive rational weights give a positive combination of
            // adjacent differences in the open span. Check the same cone
            // for every generator over the complete XY rectangle.
            for pair in controls.windows(2) {
                if !admit() {
                    return Err(EnclosureError::WorkLimit);
                }
                let [dx, dy, dz] = core::array::from_fn(|i| pair[1].point[i] - pair[0].point[i]);
                let u = checked(a * (x * dy - y * dx) / rho2)?;
                let v = checked(b * dz)?;
                let advance = checked(u + v)?;
                if advance.lo <= 0. {
                    bound = None;
                    return Ok(());
                }
                let ratio = checked((u - v) / advance)?;
                bound = bound.map(|r| r.max(ratio.hi).max(-ratio.lo));
            }
            Ok(())
        })?;
        Ok(bound.filter(|_| previous.is_some()))
    }

    /// Prove strict angular travel about a frame's axis without sampling.
    ///
    /// Uses dot products of the offset from the frame origin with the X and
    /// Y columns. Use a rigid frame for a physical axis. The angle can cross
    /// the principal branch cut and may travel more than a full turn.
    /// This proves no distance to a supporting surface or loop closure.
    ///
    /// Returns `Ok(None)` if control directions cannot certify one strict
    /// sense throughout, including possible axis contact, reversals, jumps
    /// or an individual span too wide for an open half-plane. A successful
    /// direction proof may still leave the revolution count unresolved.
    /// For higher than linear degree, an inconclusive control order
    /// triggers one midpoint split before giving up on that span.
    /// Uses the supplied scratch without allocating.
    ///
    /// # Errors
    /// Fails on nonfinite frames, arithmetic limits, inadequate scratch or
    /// denied work. Each projected control is charged before use.
    pub fn angular_traversal(
        &self,
        frame: Placement3,
        scratch: &mut EnclosureScratch<3>,
        mut admit: impl FnMut() -> bool,
    ) -> Result<Option<AngularTraversal>, EnclosureError> {
        if !frame.rows.iter().flatten().all(|v| v.is_finite()) {
            return Err(EnclosureError::InvalidInput);
        }
        let column = |i: usize| frame.rows.map(|r| r[i]);
        let project = |p| {
            Ok([
                projected(p, column(3), column(0))?,
                projected(p, column(3), column(1))?,
            ])
        };
        // The clipped span hull can extend past the requested endpoint by
        // rounding. Count turns relative to the actual source endpoints.
        let first = if self.reversed { 1. } else { 0. };
        let start = project(self.enclose([first; 2], scratch, &mut admit)?.coordinates)?;
        let end = project(
            self.enclose([1. - first; 2], scratch, &mut admit)?
                .coordinates,
        )?;
        let knots = self.source.curve().knots;
        let mut previous = None;
        let mut sense = None;
        let (mut least, mut most) = (0_usize, 0_usize);
        let mut resolved = true;
        self.visit_spans([0., 1.], scratch, None, &mut admit, |k, scratch, admit| {
            // A knot of full multiplicity can disconnect two ordered arcs.
            if previous.is_some_and(|j| k - j >= self.order()) {
                resolved = false;
            }
            previous = Some(k);
            if !resolved || knots[k + 1] <= self.range[0] || knots[k] >= self.range[1] {
                return Ok(());
            }
            let order = self.order();
            let mut sweep = ordered_span(&scratch.row[..order], project, admit)?;
            if sweep.is_none() && order > 2 {
                scratch.split(order, I::p(0.5), self.weights, admit)?;
                let left = ordered_span(&scratch.left[..order], project, admit)?;
                let right = ordered_span(&scratch.right[..order], project, admit)?;
                // Each half advances less than pi. If both go the same
                // way, the outer rays distinguish a combined sweep below
                // pi from a longer one, even on an outward-clipped span.
                if let (Some(a), Some(b)) = (left, right)
                    && a.sense == b.sense
                    && direction(a.first, b.last)? == Some(a.sense)
                {
                    sweep = Some(Sweep { last: b.last, ..a });
                }
            }
            let Some(span) = sweep else {
                resolved = false;
                return Ok(());
            };
            let step = span.sense;
            if *sense.get_or_insert(step) != step {
                resolved = false;
                return Ok(());
            }
            // Each span advances by less than pi. Keep both possible
            // half-turn counts at an ambiguous ray. A later endpoint
            // can resolve the parity, even after an exact antipodal knot.
            most += 1;
            let exit = if knots[k + 1] >= self.range[1] {
                end
            } else {
                span.last
            };
            if let Some(side) = direction(start, exit)? {
                let parity = usize::from(side != step);
                least += usize::from(least % 2 != parity);
                most -= usize::from(most % 2 != parity);
            }
            Ok(())
        })?;
        // For the complete clamped curve the first and last controls
        // are exact endpoints. Identical points and strict travel force
        // a positive even count of half turns. Rounded projections alone
        // cannot distinguish closure from either side of the starting ray.
        let points = self.source.curve().points;
        if resolved
            && self.range == self.source.domain()
            && self.range[0] == knots[0]
            && knots.last() == Some(&self.range[1])
            && points.first() == points.last()
        {
            least = (least + least % 2).max(2);
            most -= most % 2;
            resolved = least <= most;
        }
        Ok(sense
            .filter(|_| resolved)
            .map(|direction| AngularTraversal {
                direction: if self.reversed {
                    direction.opposite()
                } else {
                    direction
                },
                complete_turns: (least / 2 == most / 2).then_some(least / 2),
            }))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        NurbsCurve,
        enclosure::{PreparationLimits, SourceRange},
    };
    use alloc::vec;

    fn prepare(curve: &NurbsCurve<3>, range: SourceRange) -> PreparedNurbsEnclosure<'_, 3> {
        PreparedNurbsEnclosure::prepare(
            curve.view(),
            range,
            PreparationLimits {
                max_controls: 16,
                max_work: 1000,
            },
        )
        .unwrap()
    }

    #[test]
    fn diagonal_graph_permits_axis_tangencies_but_refuses_backtracking() {
        let query = |h, limit| {
            let curve = NurbsCurve::new(
                3,
                vec![0., 0., 0., 1., 1., 1.],
                vec![[1., 0., 0.], [1., 0., h], [1., 0.1, h]],
                None,
            )
            .unwrap();
            let source = prepare(&curve, SourceRange::UNIT);
            let mut cost = 0;
            let slope = source.cylindrical_graph_slope(
                Placement3::IDENTITY,
                [1., 1.],
                &mut EnclosureScratch::new(3).unwrap(),
                || {
                    cost += 1;
                    cost <= limit
                },
            );
            (cost, slope)
        };
        let (cost, result) = query(0.1, 1000);
        let slope = result.unwrap().unwrap();
        assert!((1.0..1.1).contains(&slope));
        assert_eq!(query(0.1, cost - 1).1, Err(EnclosureError::WorkLimit));
        assert_eq!(query(-0.1, 1000).1, Ok(None));
    }

    #[test]
    fn exact_closure_resolves_one_or_more_turns_in_either_direction() {
        let mut scratch = EnclosureScratch::new(2).unwrap();
        for turns in [1, 2] {
            let n = 4 * turns;
            let mut knots = vec![0.];
            knots.extend((0..=n).map(|i| i as f64));
            knots.push(n as f64);
            let quarter = [[1., 0., 0.], [0., 1., 0.], [-1., 0., 0.], [0., -1., 0.]];
            let c =
                NurbsCurve::new(2, knots, (0..=n).map(|i| quarter[i % 4]).collect(), None).unwrap();
            for reversed in [false, true] {
                let source = prepare(
                    &c,
                    SourceRange {
                        parameters: [0., n as f64],
                        reversed,
                    },
                );
                let proof = source
                    .angular_traversal(Placement3::IDENTITY, &mut scratch, || true)
                    .unwrap()
                    .unwrap();
                assert_eq!(proof.complete_turns, Some(turns));
            }
        }
    }

    #[test]
    fn antipodal_knots_do_not_hide_subsequent_turns() {
        let c = NurbsCurve::new(
            2,
            vec![0., 0., 1., 2., 3., 4., 5., 5.],
            vec![
                [1., 0., 0.],
                [0., 1., 0.],
                [-1., 0., 0.],
                [0., -1., 0.],
                [1., 0., 0.],
                [0., 1., 0.],
            ],
            None,
        )
        .unwrap();
        let mut scratch = EnclosureScratch::new(2).unwrap();
        for (end, expected) in [(2., Some(0)), (3., Some(0)), (4., None), (5., Some(1))] {
            let source = prepare(
                &c,
                SourceRange {
                    parameters: [0., end],
                    reversed: false,
                },
            );
            assert_eq!(
                source
                    .angular_traversal(Placement3::IDENTITY, &mut scratch, || true)
                    .unwrap()
                    .unwrap()
                    .complete_turns,
                expected
            );
        }
    }

    #[test]
    fn a_cut_crossing_is_distinct_from_a_full_turn() {
        let mut scratch = EnclosureScratch::new(2).unwrap();
        // Start at zero, visit the second and third quadrants, and
        // finish immediately before, on, or after the starting ray.
        for (y, turns) in [(-1e-7, Some(0)), (0., None), (1e-7, Some(1))] {
            let c = NurbsCurve::new(
                2,
                vec![0., 0., 1., 2., 3., 3.],
                vec![[1., 0., 0.], [-1., 1., 1.], [-1., -1., 2.], [1., y, 3.]],
                Some(vec![1., 0.25, 1.5, 1.]),
            )
            .unwrap();
            for reversed in [false, true] {
                let source = prepare(
                    &c,
                    SourceRange {
                        parameters: [0., 3.],
                        reversed,
                    },
                );
                let proof = source
                    .angular_traversal(Placement3::IDENTITY, &mut scratch, || true)
                    .unwrap()
                    .unwrap();
                assert_eq!(
                    proof.direction,
                    if reversed {
                        AngularDirection::Decreasing
                    } else {
                        AngularDirection::Increasing
                    }
                );
                assert_eq!(proof.complete_turns, turns);
            }
            let clipped = prepare(
                &c,
                SourceRange {
                    parameters: [0.75, 2.],
                    reversed: false,
                },
            );
            assert_eq!(
                clipped
                    .angular_traversal(Placement3::IDENTITY, &mut scratch, || true)
                    .unwrap()
                    .unwrap()
                    .complete_turns,
                Some(0)
            );
        }
    }

    #[test]
    fn count_accumulates_across_turns_and_detects_a_late_reversal() {
        // Three edges per revolution. No intermediate vertex is on
        // the starting ray or its opposite.
        for (last, expected) in [(0.1, Some(2)), (-0.1, Some(1))] {
            let points = vec![
                [1., 0., 0.],
                [-1., 1., 1.],
                [-1., -1., 2.],
                [1., 0.1, 3.],
                [-1., 1., 4.],
                [-1., -1., 5.],
                [1., last, 6.],
                [1., -1., 7.],
            ];
            let curve = NurbsCurve::new(
                2,
                vec![0., 0., 1., 2., 3., 4., 5., 6., 7., 7.],
                points,
                None,
            )
            .unwrap();
            let mut scratch = EnclosureScratch::new(2).unwrap();
            let mut check = |end| {
                prepare(
                    &curve,
                    SourceRange {
                        parameters: [0., end],
                        reversed: false,
                    },
                )
                .angular_traversal(Placement3::IDENTITY, &mut scratch, || true)
                .unwrap()
            };
            assert_eq!(check(6.).unwrap().complete_turns, expected);
            assert_eq!(check(7.), None);
        }
    }

    #[test]
    fn rejects_retracing_axis_contact_and_a_knot_jump() {
        let mut scratch = EnclosureScratch::new(4).unwrap();
        for curve in [
            // Each half is ordered, but together they exceed half a turn.
            NurbsCurve::new(
                4,
                vec![0., 0., 0., 0., 1., 1., 1., 1.],
                vec![[1., 0., 0.], [1., 2., 0.], [-2., 1., 0.], [-1., -1., 0.]],
                None,
            )
            .unwrap(),
            NurbsCurve::new(
                3,
                vec![0., 0., 0., 1., 1., 1.],
                vec![[1., 0., 0.], [0., 1., 0.], [1., 0.1, 0.]],
                None,
            )
            .unwrap(),
            NurbsCurve::line([1., 0., 0.], [-1., 0., 1.]).unwrap(),
            NurbsCurve::new(
                2,
                vec![0., 0., 0.5, 0.5, 1., 1.],
                vec![[1., 0., 0.], [0., 1., 0.], [1., 0., 0.], [0., 1., 0.]],
                None,
            )
            .unwrap(),
        ] {
            let source = prepare(&curve, SourceRange::UNIT);
            assert_eq!(
                source.angular_traversal(Placement3::IDENTITY, &mut scratch, || true),
                Ok(None)
            );
        }
    }

    #[test]
    fn a_reversed_control_pair_need_not_reverse_the_curve() {
        let mut scratch = EnclosureScratch::new(4).unwrap();
        for (y, expected) in [(0.5, true), (-0.75, false)] {
            // At x=1 the angle follows y. With y=0.5 the derivative
            // has Bernstein controls [3, -1.5, 3] and minimum 0.75.
            // With y=-0.75 the derivative at the midpoint is negative.
            let curve = NurbsCurve::new(
                4,
                vec![0., 0., 0., 0., 1., 1., 1., 1.],
                vec![[1., 0., 0.], [1., 1., 1.], [1., y, 2.], [1., 1.5, 3.]],
                None,
            )
            .unwrap();
            let source = prepare(&curve, SourceRange::UNIT);
            let mut work = 0;
            let proof = source
                .angular_traversal(Placement3::IDENTITY, &mut scratch, || {
                    work += 1;
                    true
                })
                .unwrap();
            assert_eq!(
                proof,
                expected.then_some(AngularTraversal {
                    direction: AngularDirection::Increasing,
                    complete_turns: Some(0)
                })
            );
            assert_eq!(
                source.angular_traversal(Placement3::IDENTITY, &mut scratch, || {
                    work -= 1;
                    work > 0
                }),
                Err(EnclosureError::WorkLimit)
            );
        }
    }

    #[test]
    fn weighted_arc_in_a_rotated_frame_charges_every_query_step() {
        let frame = Placement3::rotate_y_then_translate(0.3, -2., 8., 5.);
        let curve = NurbsCurve::new(
            3,
            vec![0., 0., 0., 1., 1., 1.],
            [[1., 0., 2.], [1., 1., -1.], [0., 1., 5.]]
                .map(|p| frame.transform_point(p))
                .to_vec(),
            Some(vec![1., core::f64::consts::FRAC_1_SQRT_2, 1.]),
        )
        .unwrap();
        let source = prepare(
            &curve,
            SourceRange {
                parameters: [0.125, 0.875],
                reversed: false,
            },
        );
        let mut scratch = EnclosureScratch::new(3).unwrap();
        let mut run = |limit| {
            let mut steps = 0;
            let result = source.angular_traversal(frame, &mut scratch, || {
                steps += 1;
                steps <= limit
            });
            (result, steps)
        };
        let (result, work) = run(1000);
        assert_eq!(
            result,
            Ok(Some(AngularTraversal {
                direction: AngularDirection::Increasing,
                complete_turns: Some(0)
            }))
        );
        for limit in 0..work {
            assert_eq!(run(limit), (Err(EnclosureError::WorkLimit), limit + 1));
        }
    }
}
