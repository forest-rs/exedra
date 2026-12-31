// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Two natural rails joined by graphs that cross the chart.

use super::*;
use alloc::vec::Vec;

pub(super) struct Layout {
    pub starts: [usize; 4],
    pub across: usize,
    pub uv: Vec<[f64; 2]>,
    pub gap: f64,
}

// The cycle is already connected and has distinct vertex identities.
// Locate corners first. A remaining vertex must identify one natural
// side, including junctions where a cut follows part of that side.
pub(super) fn layout<E>(
    net: &NurbsSurface,
    sides: &[Curve; 4],
    sense: Sense,
    vertices: &[Point],
    edges: &[Edge<E>],
    chain: &[Coedge],
    tol: f64,
    work: &mut Work<'_>,
) -> Result<Layout, Error> {
    let mut uv = Vec::with_capacity(chain.len());
    let [u, v] = net.orders();
    let domain = net.domain();
    let mut gap = 0_f64;
    'vertices: for co in chain {
        let e = &edges[co.edge.index()];
        let p = vertices[if co.reversed { e.end } else { e.start }.index()];
        for k in [0, 2] {
            for (t, c) in ends(&sides[k]).into_iter().enumerate() {
                let g = distance(c, p)?;
                if g <= tol {
                    uv.push([domain[0][t], domain[1][k / 2]]);
                    gap = gap.max(g);
                    continue 'vertices;
                }
            }
        }
        let mut found = None;
        for (k, side) in sides.iter().enumerate() {
            let Some(t) = split::project(side, p, tol, work)? else {
                continue;
            };
            let axis = k % 2;
            let mut q = [domain[1 - axis][usize::from(k == 1 || k == 2)]; 2];
            q[axis] = t;
            let rows = work.left.rows(u.max(v) as usize)?;
            let g = net
                .enclose(q.map(|t| [t; 2]), rows, || work.budget.enclosure())?
                .distance_bounds(p)?[1];
            if g <= tol {
                if found.replace(q).is_some() {
                    return Err(Error::Layout);
                }
                gap = gap.max(g);
            }
        }
        uv.push(found.ok_or(Error::Layout)?);
    }
    let step = if sense == Sense::Forward { 1 } else { 3 };
    'axis: for across in 0..2 {
        let mut starts = [usize::MAX; 4];
        for k in [1 - across, 3 - across] {
            let rail = domain[across][usize::from(k == 1 || k == 2)];
            let on = |i: usize| uv[i][across] == rail;
            for i in 0..uv.len() {
                let j = (i + 1) % uv.len();
                if !on(i) && on(j) {
                    if starts[k] != usize::MAX {
                        continue 'axis;
                    }
                    starts[k] = j;
                }
                if on(i) && !on(j) {
                    starts[(k + step) % 4] = i;
                }
            }
        }
        if starts.contains(&usize::MAX) {
            continue;
        }
        // Each chain must advance in its assigned direction. A rail
        // with just one vertex needs an exact pole proof below.
        for k in 0..4 {
            let a = starts[k];
            let n = (starts[(k + step) % 4] + uv.len() - a) % uv.len();
            if n == 0 {
                let [p, q] = ends(&sides[k]);
                if k % 2 == across || p != q {
                    continue 'axis;
                }
                continue;
            }
            for j in 0..n {
                let x = uv[(a + j) % uv.len()][k % 2];
                let y = uv[(a + j + 1) % uv.len()][k % 2];
                if x == y || (x > y) != inverted(k, sense) {
                    continue 'axis;
                }
            }
        }
        return Ok(Layout {
            starts,
            across,
            uv,
            gap,
        });
    }
    Err(Error::Layout)
}

impl SplineBoundary {
    // Over either graph the maximum slope from its rail endpoint occurs
    // at a sample because each segment is affine. Ignore inward travel.
    pub(in crate::validation) fn rail_factor(
        &self,
        net: &NurbsSurface,
        side: usize,
        ends: [f64; 2],
    ) -> Option<f64> {
        let along = side % 2;
        let across = 1 - along;
        let full = net.domain()[along];
        let fixed = net.domain()[across][usize::from(side == 1 || side == 2)];
        let mut slope = 0_f64;
        for (k, cut) in [ends[0].min(ends[1]), ends[0].max(ends[1])]
            .into_iter()
            .enumerate()
        {
            if cut == full[k] {
                continue;
            }
            let index = if along == 0 { [3, 1] } else { [0, 2] };
            let SplineSide::Graph(traces) = &self.sides[index[k]] else {
                return None;
            };
            for p in traces.iter().flat_map(|t| &t.samples) {
                let dy = if k == 0 {
                    cut - p.uv[along]
                } else {
                    p.uv[along] - cut
                };
                if dy > 0. {
                    let dx = (p.uv[across] - fixed).abs().next_down();
                    if dx <= 0. {
                        return None;
                    }
                    slope = slope.max((dy.next_up() / dx).next_up());
                }
            }
        }
        if slope == 0. {
            return Some(1.);
        }
        // If the off-rail rational basis weight is t, the point is at
        // most t * weight_ratio * width from the clamped rail in parameter
        // space. The endpoint basis is (1-x/width)^degree in the first
        // span and vanishes elsewhere. The full domain width is a safe
        // upper bound on the first span length at either end.
        let ratio = if let Some(w) = net.weights() {
            let min = w.iter().copied().fold(f64::INFINITY, f64::min);
            let max = w.iter().copied().fold(0., f64::max);
            (max / min).next_up()
        } else {
            1.
        };
        let [u, v] = net.domain()[across];
        let width = (v - u).next_up();
        // Bound the speed of the rational side in hull diameters per
        // parameter unit via the derivative control differences. Each
        // weighted offset from the curve point is bounded by the largest
        // weight times the diameter. Each difference has two terms, and
        // the rational denominator is at least the smallest weight.
        let step = net.knots()[along]
            .windows(2)
            .filter(|k| k[1] > k[0])
            .map(|k| (k[1] - k[0]).next_down())
            .fold(f64::INFINITY, f64::min);
        if step <= 0. {
            return None;
        }
        let degree = f64::from(net.orders()[along] - 1);
        let scale = [slope, ratio, ratio, 2. * degree]
            .into_iter()
            .fold((width / step).next_up(), |s, x| (s * x).next_up());
        let factor = (1. + scale).next_up();
        factor.is_finite().then_some(factor)
    }

    // Since each transverse edge is a strict graph and its UV pieces
    // are affine, extrema occur at samples. Disjoint ordinate ranges
    // prove both nonintersection and a lower bound on chart separation.
    pub(in crate::validation) fn strip_separation(&self, net: &NurbsSurface) -> Option<f64> {
        let across = self
            .sides
            .iter()
            .position(|s| matches!(s, SplineSide::Graph(_)))?
            % 2;
        let along = 1 - across;
        let [mut lo, mut hi] = net.domain()[along];
        let low = if across == 0 { 0 } else { 3 };
        if let SplineSide::Graph(traces) = &self.sides[low] {
            for p in traces.iter().flat_map(|t| &t.samples) {
                lo = lo.max(p.uv[along]);
            }
        }
        if let SplineSide::Graph(traces) = &self.sides[low ^ 2] {
            for p in traces.iter().flat_map(|t| &t.samples) {
                hi = hi.min(p.uv[along]);
            }
        }
        Some((hi - lo).next_down())
    }
}
