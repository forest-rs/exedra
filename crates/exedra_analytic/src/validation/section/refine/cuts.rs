// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Conservative restriction of parameter rectangles by certified trims.

use super::{Rect, Uv};
use crate::geometry::{NurbsSurface, ParameterRange};
use crate::validation::{SplineSide, spline::Patch};
use alloc::vec::Vec;

#[derive(Debug, Default)]
pub(super) struct Cuts {
    segments: Vec<[Uv; 2]>,
    boxes: Vec<Rect>,
}

const MAX_SEGMENTS: usize = 512;

impl Cuts {
    // A trace is affine between knots in UV by construction. Do not use
    // polylines approximating a curved trim as an exclusion test.
    pub(super) fn spline(net: &NurbsSurface, patch: &Patch) -> Option<Self> {
        let mut edges = Vec::new();
        let add = |edges: &mut Vec<_>, traces: &[crate::validation::SplineTrace]| {
            for t in traces {
                if t.samples.len().saturating_sub(1) > MAX_SEGMENTS - edges.len() {
                    return None;
                }
                edges.extend(t.samples.windows(2).map(|w| [w[0].uv, w[1].uv]));
            }
            Some(())
        };
        match patch {
            Patch::Trimmed { rings, .. } => {
                for r in rings {
                    add(&mut edges, r)?;
                }
            }
            Patch::Natural(b) => {
                if !b.sides.iter().any(|s| matches!(s, SplineSide::Graph(_))) {
                    return None;
                }
                for (k, s) in b.sides.iter().enumerate() {
                    let fixed = net.domain()[1 - k % 2][usize::from(k == 1 || k == 2)];
                    let at = |t| if k % 2 == 0 { [t, fixed] } else { [fixed, t] };
                    match s {
                        SplineSide::Graph(traces) => add(&mut edges, traces)?,
                        SplineSide::Split(spans) => {
                            if spans.len() > MAX_SEGMENTS - edges.len() {
                                return None;
                            }
                            for r in spans {
                                edges.push(r.parameters.map(at));
                            }
                        }
                        _ if edges.len() >= MAX_SEGMENTS => return None,
                        _ => edges.push(net.domain()[k % 2].map(at)),
                    }
                }
            }
        }
        Some(Self {
            segments: edges,
            boxes: Vec::new(),
        })
    }

    // An exterior loop bounds the entire retained region, even with
    // holes. Harmonic pieces use extrema over each span, never chords.
    pub(super) fn explicit(&mut self, record: &crate::body::LoopTrims) -> Option<()> {
        use crate::body::TrimCurve;
        self.segments.clear();
        self.boxes.clear();
        for t in &record.curves {
            match *t {
                TrimCurve::Line { start, end } => self.segments.push([start, end]),
                TrimCurve::Harmonic {
                    origin,
                    linear,
                    cosine,
                    sine,
                    range,
                } => {
                    for k in 0..8 {
                        let from = range.at(f64::from(k) / 8.)?;
                        let to = range.at(f64::from(k + 1) / 8.)?;
                        let span = TrimCurve::Harmonic {
                            origin,
                            linear,
                            cosine,
                            sine,
                            range: ParameterRange::new(from, to).ok()?,
                        };
                        self.boxes.push(span.bounds()?);
                    }
                }
                TrimCurve::Nurbs { ref curve, .. } => {
                    // The complete net also bounds a restricted piece.
                    if curve.points().len() > 1024 {
                        return None;
                    }
                    // Positive weights can change the parameterization
                    // of a linear span but cannot take it off the segment.
                    // Include even repeated knots and unused spans of a
                    // restricted curve. They can only widen this bound.
                    if curve.order() == 2
                        && self.segments.len() + curve.points().len() - 1 <= MAX_SEGMENTS
                    {
                        self.segments
                            .extend(curve.points().windows(2).map(|w| [w[0], w[1]]));
                        continue;
                    }
                    self.boxes.push(core::array::from_fn(|i| {
                        curve
                            .points()
                            .iter()
                            .fold([f64::INFINITY, f64::NEG_INFINITY], |[a, b], p| {
                                [a.min(p[i]), b.max(p[i])]
                            })
                    }));
                }
                _ => self.boxes.push(t.bounds()?),
            }
        }
        Some(())
    }

    // At fixed U the extreme V coordinates are attained on the trim.
    // Over a U interval, each affine segment attains them at one of
    // its clipped ends. The same argument applies with U and V exchanged.
    pub(super) fn clip(&self, mut r: Rect) -> Option<Rect> {
        if self.segments.is_empty() && self.boxes.is_empty() {
            return Some(r);
        }
        // Include the chart closure tolerance between consecutive trims.
        let pad = r.map(|[a, b]| 1024. * f64::EPSILON * a.abs().max(b.abs()).max(1.));
        // The span can only grow as we inspect more trim pieces. Once
        // it covers the other interval, this pass cannot narrow it.
        // The perpendicular pass can still clip the rectangle.
        'slab: for axis in 0..2 {
            let other = 1 - axis;
            let lo = (r[axis][0] - pad[axis]).next_down();
            let hi = (r[axis][1] + pad[axis]).next_up();
            let mut low = f64::INFINITY;
            let mut high = f64::NEG_INFINITY;
            for bounds in &self.boxes {
                if bounds[axis][1] >= lo && bounds[axis][0] <= hi {
                    low = low.min(bounds[other][0]);
                    high = high.max(bounds[other][1]);
                    if low <= r[other][0] && high >= r[other][1] {
                        continue 'slab;
                    }
                }
            }
            for &[p, q] in &self.segments {
                let (a, b) = if p[axis] <= q[axis] { (p, q) } else { (q, p) };
                if a[axis] > hi || b[axis] < lo {
                    continue;
                }
                let (min, max) = (a[other].min(b[other]), a[other].max(b[other]));
                if min >= low && max <= high {
                    continue;
                }
                let at = |x: f64, upper: bool| {
                    // This endpoint is strictly inside the segment.
                    // Both differences are positive. Round the fraction
                    // toward the requested ordinate, reversing the
                    // direction for a descending segment.
                    let num = x - a[axis];
                    let den = b[axis] - a[axis];
                    let delta = b[other] - a[other];
                    let t = if upper == (delta >= 0.) {
                        (num.next_up() / den.next_down()).next_up().min(1.)
                    } else {
                        (num.next_down() / den.next_up()).next_down().max(0.)
                    };
                    if !den.is_finite() || delta.abs() >= f64::MAX {
                        return if upper { max } else { min };
                    }
                    if upper {
                        (a[other] + (t * delta.next_up()).next_up())
                            .next_up()
                            .min(max)
                    } else {
                        (a[other] + (t * delta.next_down()).next_down())
                            .next_down()
                            .max(min)
                    }
                };
                let [left, right] = if a[other] <= b[other] {
                    [lo, hi]
                } else {
                    [hi, lo]
                };
                low = low.min(if left > a[axis] && left < b[axis] {
                    at(left, false)
                } else {
                    min
                });
                high = high.max(if right > a[axis] && right < b[axis] {
                    at(right, true)
                } else {
                    max
                });
                if low <= r[other][0] && high >= r[other][1] {
                    continue 'slab;
                }
            }
            r[other] = [
                (low - pad[other]).next_down().max(r[other][0]),
                (high + pad[other]).next_up().min(r[other][1]),
            ];
            if r[other][0] > r[other][1] {
                return None;
            }
        }
        Some(r)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::body::{LoopId, LoopTrims, TrimCurve};

    #[test]
    fn rational_linear_spans_bound_a_slab_without_filling_the_control_box() {
        let mut cuts = Cuts::default();
        let curve = exedra_curves::NurbsCurve::new(
            2,
            alloc::vec![0., 0., 0.5, 1., 1.],
            alloc::vec![[0., 0.], [1., 1.], [2., 0.]],
            Some(alloc::vec![1., 4., 2.]),
        )
        .unwrap();
        let record = LoopTrims {
            loop_id: LoopId(0),
            curves: alloc::vec![
                TrimCurve::Nurbs {
                    curve,
                    range: ParameterRange::UNIT
                },
                TrimCurve::Line {
                    start: [2., 0.],
                    end: [0., 0.]
                },
            ],
        };
        cuts.explicit(&record).unwrap();
        let rect = [[0.125, 0.25], [0., 1.]];
        let [_, [lo, hi]] = cuts.clip(rect).unwrap();
        assert_eq!(lo, 0.);
        assert!((0.25..0.251).contains(&hi));

        // Reusing the scratch with a curved span must retain its
        // interior, even though the endpoint chord lies at y=0.
        let curved = exedra_curves::NurbsCurve::new(
            3,
            alloc::vec![0., 0., 0., 1., 1., 1.],
            alloc::vec![[0., 0.], [1., 4.], [2., 0.]],
            None,
        )
        .unwrap();
        let mut record = record;
        record.curves[0] = TrimCurve::Nurbs {
            curve: curved,
            range: ParameterRange::UNIT,
        };
        cuts.explicit(&record).unwrap();
        // At t=1/8, x=1/4 and y=7/8.
        assert!(cuts.clip(rect).unwrap()[1][1] >= 0.875);
    }

    #[test]
    fn a_slab_can_cut_both_sloping_edges_without_containing_a_vertex() {
        let mut cuts = Cuts::default();
        let triangle = [[0., 0.], [1., 1.], [1., -1.], [0., 0.]];
        for edge in triangle.windows(2) {
            cuts.segments.push([edge[0], edge[1]]);
        }
        let input = [[0.125, 0.25], [-1., 1.]];
        let [u, [low, high]] = cuts.clip(input).unwrap();
        assert_eq!(u, input[0]);
        assert!((-0.251..=-0.25).contains(&low));
        assert!((0.25..=0.251).contains(&high));
        for e in &mut cuts.segments {
            e.reverse();
        }
        assert_eq!(cuts.clip(input), Some([u, [low, high]]));
    }

    #[test]
    fn covering_one_axis_still_allows_the_perpendicular_cut() {
        let mut cuts = Cuts::default();
        let r = [[-2., 2.], [-0.25, 0.25]];
        let expected = [[-1., 1.], [-1., 1.]];
        cuts.boxes.push(expected);
        let [x, y] = cuts.clip(r).unwrap();
        assert_eq!(y, r[1]);
        assert!((-1.001..=-1.).contains(&x[0]));
        assert!((1.0..=1.001).contains(&x[1]));
        cuts.boxes.clear();
        let ring = [[-1., -1.], [1., -1.], [1., 1.], [-1., 1.], [-1., -1.]];
        cuts.segments.extend(ring.windows(2).map(|w| [w[0], w[1]]));
        assert_eq!(cuts.clip(r), Some([x, y]));
    }

    #[test]
    fn an_overflowing_span_keeps_both_end_ordinates() {
        let mut cuts = Cuts::default();
        let m = f64::MAX;
        cuts.segments.extend([
            [[-m, -2.], [m, 3.]],
            [[m, 3.], [m, -2.]],
            [[m, -2.], [-m, -2.]],
        ]);
        let input = [[-0.5, 0.5], [-2., 3.]];
        assert_eq!(cuts.clip(input), Some(input));
    }

    #[test]
    fn the_top_of_a_rotated_circular_trim_survives_between_span_ends() {
        let mut cuts = Cuts::default();
        let range = ParameterRange::new(0.2, 0.2 + core::f64::consts::TAU).unwrap();
        cuts.explicit(&LoopTrims {
            loop_id: LoopId(0),
            curves: alloc::vec![TrimCurve::Harmonic {
                origin: [0.; 2],
                linear: [0.; 2],
                cosine: [1., 0.],
                sine: [0., 1.],
                range
            }],
        })
        .unwrap();
        let [_, [low, high]] = cuts.clip([[-0.01, 0.01], [-2., 2.]]).unwrap();
        assert!(low <= -1. && high >= 1.);
    }
}
