// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Spline charts with independently sampled, shared boundary chains.

use super::{Body, Chains, FaceId, RealizationError as Error, RealizationPolicy, Sense};
use crate::{
    geometry::NurbsSurface,
    validation::{SplineSample, SplineSide, SplineSpan, spline::Patch},
};
use alloc::vec::Vec;
use exedra_curves::enclosure::{EnclosureError, EnclosureScratch};
use exedra_math::{dot, norm, sub};

type Point = [f64; 3];

pub(in crate::realize) struct Plan {
    boundary: Patch,
    spacing: [f64; 3],
}

impl Plan {
    pub(in crate::realize) fn new(boundary: Patch) -> Self {
        Self {
            boundary,
            spacing: [0.; 3],
        }
    }
}

// Derivatives guide the initial spacing only. Each emitted triangle is
// checked independently against the original rational net below.
fn spacing(s: &NurbsSurface, id: FaceId) -> Result<[f64; 3], Error> {
    let mut h = [0_f64; 3];
    for i in 0..=4 {
        for j in 0..=4 {
            let uv = core::array::from_fn(|k| {
                let [a, b] = s.domain()[k];
                let index = [i, j][k];
                if index == 4 {
                    b
                } else {
                    a + (b - a) * (f64::from(index) / 4.)
                }
            });
            let e = s
                .evaluation(uv)
                .ok_or(Error::NonFiniteFaceSample { face: id, uv })?;
            for (d, v) in h.iter_mut().zip([e.duu, e.duv, e.dvv]) {
                *d = d.max(norm(v));
            }
        }
    }
    let [du, dv] = s.domain().map(|[a, b]| b - a);
    // Distribute the mixed term even for a bilinear saddle.
    let h = [h[0] + h[1] * (dv / du), 0., h[2] + h[1] * (du / dv)];
    if h.iter().any(|d| !d.is_finite()) {
        return Err(Error::UnsupportedSurfaceTrim { face: id });
    }
    Ok(h)
}

#[expect(
    clippy::cast_possible_truncation,
    reason = "the interval count is checked against the u32 limit"
)]
pub(super) fn prepare(
    s: &NurbsSurface,
    id: FaceId,
    plan: &mut Plan,
    counts: &mut [u32],
    policy: &RealizationPolicy,
) -> Result<(), Error> {
    // Following the two graphs shifts a grid step along the rails
    // by at most slope * step_across. Split the squared displacement
    // with (a+b)^2 <= 2a^2 + 2b^2. As with rectangles these estimates
    // only choose samples. The net independently bounds every triangle.
    let base = spacing(s, id)?;
    let natural = match &plan.boundary {
        Patch::Natural(b) => b,
        Patch::Trimmed { rings, .. } => {
            // Bound each UV coordinate's speed in edge fractions. This guides
            // the shared edge schedule even for a closed, non-monotone path.
            plan.spacing = base;
            for trace in rings.iter().flatten() {
                let mut steps = 1_f64;
                for w in trace.samples.windows(2) {
                    let [du, dv] = core::array::from_fn(|k| {
                        (w[1].uv[k] - w[0].uv[k]) / (w[1].fraction - w[0].fraction)
                    });
                    let n = libm::ceil(libm::sqrt(
                        (base[0] * du * du + base[2] * dv * dv) / policy.tolerance,
                    ));
                    if !n.is_finite() || n > f64::from(policy.max_edge_segments) {
                        return Err(Error::SurfaceSampling {
                            face: id,
                            intervals: [n as u32; 2],
                            maximum: policy.max_edge_segments,
                        });
                    }
                    steps = steps.max(n);
                }
                let count = &mut counts[trace.coedge.edge.index()];
                *count = (*count).max(steps as u32);
            }
            return Ok(());
        }
    };
    let mut h = base;
    for (side, boundary) in natural.sides.iter().enumerate() {
        if let SplineSide::Graph(traces) = boundary {
            let k = side % 2;
            for pair in traces.iter().flat_map(|t| t.samples.windows(2)) {
                let (a, b) = (pair[0].uv, pair[1].uv);
                let slope = (b[1 - k] - a[1 - k]) / (b[k] - a[k]);
                h[2 * k] = h[2 * k].max(base[2 * k] + 2. * slope * slope * base[2 * (1 - k)]);
                h[2 * (1 - k)] = 2. * base[2 * (1 - k)];
            }
        }
    }
    if h.iter().any(|v| !v.is_finite()) {
        return Err(Error::UnsupportedSurfaceTrim { face: id });
    }
    plan.spacing = h;
    for (side, boundary) in natural.sides.iter().enumerate() {
        let axis = side % 2;
        let mut request = |edge: crate::body::EdgeId, [a, b]: [f64; 2]| {
            let n = libm::ceil((b - a).abs() * libm::sqrt(h[2 * axis] / policy.tolerance)).max(1.);
            if n > f64::from(policy.max_edge_segments) {
                let mut intervals = [0; 2];
                intervals[axis] = n as u32;
                return Err(Error::SurfaceSampling {
                    face: id,
                    intervals,
                    maximum: policy.max_edge_segments,
                });
            }
            counts[edge.index()] = counts[edge.index()].max(n as u32);
            Ok(())
        };
        match boundary {
            SplineSide::Edge(co) => request(co.edge, s.domain()[axis])?,
            SplineSide::Graph(traces) => {
                for t in traces {
                    request(
                        t.coedge.edge,
                        [t.samples[0].uv[axis], t.samples.last().unwrap().uv[axis]],
                    )?;
                }
            }
            SplineSide::Split(spans) => {
                for span in spans {
                    request(span.coedge.edge, span.parameters)?;
                }
            }
            SplineSide::Seam | SplineSide::Pole => {
                return Err(Error::UnsupportedSurfaceTrim { face: id });
            }
        }
    }
    Ok(())
}

// The proof samples follow the coedge. A face with reverse sense
// walks them backwards to build a counterclockwise chart.
fn interpolate(samples: &[SplineSample], fraction: f64) -> [f64; 2] {
    let i = samples.partition_point(|p| p.fraction < fraction);
    let b = samples[i];
    if fraction == b.fraction {
        return b.uv;
    }
    let a = samples[i - 1];
    let t = (fraction - a.fraction) / (b.fraction - a.fraction);
    core::array::from_fn(|k| a.uv[k] + t * (b.uv[k] - a.uv[k]))
}

// A chart chord can be accurate enough for admission but put a shared
// boundary sample beyond the first interior grid row. Fit the UV to its
// actual edge position before building that grid. Keep the best iterate,
// the knot domain and the traversal order within this span.
fn fit_graph_sample(
    net: &NurbsSurface,
    point: Point,
    mut uv: [f64; 2],
    axis: usize,
    [a, b]: [f64; 2],
) -> [f64; 2] {
    let mut best = uv;
    let mut error = f64::INFINITY;
    for _ in 0..5 {
        let Some(e) = net.evaluation(uv) else { break };
        let residual = sub(point, e.point);
        let d = dot(residual, residual);
        if !d.is_finite() || d >= error {
            break;
        }
        error = d;
        best = uv;
        let Some([du, dv]) = crate::geometry::tangent_step(&e, residual) else {
            break;
        };
        let next = [uv[0] + du, uv[1] + dv];
        if next == uv
            || !(a.min(b) < next[axis] && next[axis] < a.max(b))
            || !next
                .into_iter()
                .zip(net.domain())
                .all(|(v, [lo, hi])| lo <= v && v <= hi)
        {
            break;
        }
        uv = next;
    }
    best
}

pub(super) struct Chart<'a> {
    net: &'a NurbsSurface,
    face: FaceId,
    pub(super) xyz: Vec<Point>,
    pub(super) layout: Option<super::rectangle::Layout>,
    pub(super) spacing: [f64; 3],
}

impl<'a> Chart<'a> {
    pub(super) fn new<F, E>(
        body: &Body<F, E>,
        id: FaceId,
        net: &'a NurbsSurface,
        plan: &Plan,
        chains: &Chains,
        points: &mut Vec<[f64; 2]>,
        indices: &mut Vec<u32>,
        holes: &mut Vec<core::ops::Range<usize>>,
    ) -> Result<Self, Error> {
        super::super::check_table_capacity::<Point>(
            "spline triangle positions",
            points.capacity(),
        )?;
        let mut xyz = Vec::with_capacity(points.capacity());
        let mut corners = [0; 4];
        let mut across = None;
        let reverse = body.faces()[id.index()].sense == Sense::Reverse;
        let refuse = || Error::UnsupportedSurfaceTrim { face: id };
        let natural = match &plan.boundary {
            Patch::Natural(b) => b,
            Patch::Trimmed { rings, .. } => {
                for ring in rings {
                    let start = points.len();
                    for trace in ring {
                        let co = trace.coedge;
                        let chain = chains.get(co.edge);
                        let n = chain.len() - 1;
                        for k in 0..n {
                            let j = if co.reversed { n - k } else { k };
                            let p = body
                                .edge_point(co.edge, j as f64 / n as f64)
                                .ok_or_else(refuse)?;
                            points.push(interpolate(&trace.samples, k as f64 / n as f64));
                            indices.push(chain[j]);
                            xyz.push(p);
                        }
                    }
                    if reverse {
                        points[start..].reverse();
                        indices[start..].reverse();
                        xyz[start..].reverse();
                    }
                    if start > 0 {
                        holes.push(start..points.len());
                    }
                }
                return Ok(Self {
                    net,
                    face: id,
                    xyz,
                    layout: None,
                    spacing: plan.spacing,
                });
            }
        };
        // Walk counterclockwise in parameter space. Source edge direction
        // and chart traversal direction are independent.
        for (side, boundary) in natural.sides.iter().enumerate() {
            corners[side] = points.len();
            let axis = side % 2;
            let fixed = net.domain()[1 - axis][usize::from(side == 1 || side == 2)];
            let mut append =
                |span: SplineSpan, samples: Option<&[SplineSample]>| -> Result<(), Error> {
                    let mut ab = span.parameters;
                    if reverse {
                        ab.reverse();
                    }
                    let [a, b] = ab;
                    let edge = span.coedge.edge;
                    let chain = chains.get(edge);
                    let n = chain.len() - 1;
                    let mut prior = a;
                    for k in 0..n {
                        let j = if reverse != span.coedge.reversed {
                            n - k
                        } else {
                            k
                        };
                        let p = body
                            .edge_point(edge, j as f64 / n as f64)
                            .ok_or_else(refuse)?;
                        let mut uv = [fixed; 2];
                        uv[axis] = a;
                        if let Some(samples) = samples {
                            let fraction = if reverse { n - k } else { k } as f64 / n as f64;
                            uv = interpolate(samples, fraction);
                            if k > 0 {
                                uv = fit_graph_sample(net, p, uv, axis, [prior, b]);
                            }
                        } else if k > 0 {
                            uv[axis] = a + (b - a) * (k as f64 / n as f64);
                            // A circular edge and a rational conic, for example,
                            // need not have the same speed. Project in one axis
                            // only. The triangle bound includes any residual.
                            for _ in 0..8 {
                                let e = net.evaluation(uv).ok_or_else(refuse)?;
                                let d = [e.du, e.dv][axis];
                                let next = uv[axis] + dot(sub(p, e.point), d) / dot(d, d);
                                if next == uv[axis] || !(a.min(b) < next && next < a.max(b)) {
                                    break;
                                }
                                uv[axis] = next;
                            }
                        }
                        if k > 0 && !(prior.min(b) < uv[axis] && uv[axis] < prior.max(b)) {
                            return Err(refuse());
                        }
                        prior = uv[axis];
                        points.push(uv);
                        indices.push(chain[j]);
                        xyz.push(p);
                    }
                    Ok(())
                };
            match boundary {
                SplineSide::Edge(coedge) => {
                    let mut parameters = net.domain()[axis];
                    if reverse != (side >= 2) {
                        parameters.reverse();
                    }
                    append(
                        SplineSpan {
                            coedge: *coedge,
                            parameters,
                        },
                        None,
                    )?;
                }
                SplineSide::Split(spans) => {
                    for k in 0..spans.len() {
                        append(spans[if reverse { spans.len() - 1 - k } else { k }], None)?;
                    }
                }
                SplineSide::Graph(traces) => {
                    across = Some(axis);
                    for k in 0..traces.len() {
                        let trace = &traces[if reverse { traces.len() - 1 - k } else { k }];
                        let samples = &trace.samples;
                        append(
                            SplineSpan {
                                coedge: trace.coedge,
                                parameters: [samples[0].uv[axis], samples.last().unwrap().uv[axis]],
                            },
                            Some(samples),
                        )?;
                    }
                }
                _ => return Err(refuse()),
            }
        }

        Ok(Self {
            net,
            face: id,
            xyz,
            layout: Some(if across.is_some() {
                super::rectangle::Layout { corners, across }
            } else {
                super::rectangle::corners(points).ok_or_else(refuse)?
            }),
            spacing: plan.spacing,
        })
    }

    // When the common diagonal spans the box, both triangle proofs use
    // exactly the same knot cells. Even on a skew grid only the vertex
    // residuals differ. Keep separate boxes elsewhere to avoid loosening
    // either bound.
    pub(super) fn measure(
        &self,
        points: &[[f64; 2]],
        mut cover: &[[u32; 3]],
        work: &mut u32,
    ) -> Result<f64, Error> {
        debug_assert_eq!(
            self.xyz.len(),
            points.len(),
            "each chart vertex needs one source position"
        );
        let [u, v] = self.net.orders();
        let refuse = || Error::UnsupportedSurfaceTrim { face: self.face };
        let mut scratch =
            EnclosureScratch::new((u as usize).checked_mul(v as usize).ok_or_else(refuse)?)
                .map_err(|_| refuse())?;
        let mut bound = 0_f64;
        const LIMIT: u32 = 100_000_000;
        while let Some((&t, rest)) = cover.split_first() {
            cover = rest;
            let uv = t.map(|i| points[i as usize]);
            let admit = || {
                *work += 1;
                *work <= LIMIT
            };
            let gap = if let Some(&[a, c, d]) = cover.first()
                && a == t[0]
                && c == t[2]
                && (0..2).all(|k| {
                    let range = uv[0][k].min(uv[2][k])..=uv[0][k].max(uv[2][k]);
                    range.contains(&uv[1][k]) && range.contains(&points[d as usize][k])
                }) {
                cover = &cover[1..];
                let xyz = [a, t[1], c, d].map(|i| self.xyz[i as usize]);
                if uv[1] == [uv[2][0], uv[0][1]]
                    && points[d as usize] == [uv[0][0], uv[2][1]]
                    && uv[0][0] < uv[2][0]
                    && uv[0][1] < uv[2][1]
                {
                    let range = core::array::from_fn(|k| [uv[0][k], uv[2][k]]);
                    self.net
                        .triangle_pair_gap_upper(range, xyz, &mut scratch, admit)
                } else {
                    self.net.quadrilateral_gap_upper(
                        [uv[0], uv[1], uv[2], points[d as usize]],
                        xyz,
                        &mut scratch,
                        admit,
                    )
                }
            } else {
                self.net.triangle_gap_upper(
                    uv,
                    t.map(|i| self.xyz[i as usize]),
                    &mut scratch,
                    admit,
                )
            }
            .map_err(|e| {
                if e == EnclosureError::WorkLimit {
                    Error::Budget {
                        storage: "spline proof work",
                        required: *work as usize,
                        maximum: LIMIT,
                    }
                } else {
                    refuse()
                }
            })?;
            bound = bound.max(gap);
        }
        Ok(bound)
    }
}

#[cfg(test)]
#[test]
fn fitting_a_graph_sample_cannot_reverse_the_chain_or_leave_the_chart() {
    use alloc::vec;
    let net = NurbsSurface::new(
        [2, 2],
        [vec![0., 0., 1., 1.], vec![0., 0., 1., 1.]],
        vec![[0., 0., 0.], [0., 1., 0.], [1., 0., 0.], [1., 1., 0.]],
        None,
    )
    .unwrap();
    let uv = [0.5, 0.125];
    let fit = |p, range| fit_graph_sample(&net, p, uv, 0, range);
    for pair in [[0.25, 0.75], [0.75, 0.25]] {
        assert_eq!(fit([0.625, 0.25, 0.], pair), [0.625, 0.25]);
        assert_eq!(fit([0.875, 0.25, 0.], pair), uv);
        assert_eq!(fit([0.625, -0.125, 0.], pair), uv);
    }
}
