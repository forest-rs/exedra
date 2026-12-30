// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Two natural rails joined by graphs that cross the chart.

use super::*;
use alloc::{vec, vec::Vec};
use exedra_curves::enclosure::PreparedNurbsEnclosure;
use exedra_math::{dot, sub};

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
        // Each chain must advance in its assigned direction. This also
        // rules out zero-length rails, folded graphs and extra visits.
        for k in 0..4 {
            let a = starts[k];
            let n = (starts[(k + step) % 4] + uv.len() - a) % uv.len();
            if n == 0 {
                continue 'axis;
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

pub(super) fn trace<E>(
    net: &NurbsSurface,
    co: Coedge,
    edge: &Edge<E>,
    vertices: &[Point],
    uv: [[f64; 2]; 2],
    across: usize,
    tol: f64,
    work: &mut Work<'_>,
) -> Result<(SplineTrace, f64), Error> {
    let (curve, range) = edge.regular().ok_or(Error::Edge(co.edge))?;
    let mut ends = [vertices[edge.start.index()], vertices[edge.end.index()]];
    let segment;
    let (prepared, error, mut gap) = match curve {
        Curve::Line(line) => {
            let (c, error, endpoint) = gap::line_segment(line, range, ends)?;
            segment = c;
            (
                gap::prepare(&segment, None, co.reversed, work)?,
                error,
                endpoint,
            )
        }
        _ => {
            let (source, range, error) = if matches!(curve, Curve::Nurbs(_)) {
                (curve, Some(range), 0.)
            } else {
                let Some((chords, error)) = curve.conic_chords(range, tol, work.budget) else {
                    return Err(if work.budget.refusal.is_some() {
                        Error::Limit
                    } else {
                        Error::Correspondence(co.edge)
                    });
                };
                segment = chords;
                (&segment, None, error)
            };
            let p = gap::prepare(source, range, co.reversed, work)?;
            if co.reversed {
                ends.reverse();
            }
            let g = work
                .endpoint_gap(&p, 0., ends[0])?
                .max(work.endpoint_gap(&p, 1., ends[1])?);
            (
                p,
                error,
                if error == 0. {
                    g
                } else {
                    (g + error).next_up()
                },
            )
        }
    };
    if gap > tol {
        return Err(Error::Corners(co.edge));
    }
    let a = SplineSample {
        fraction: 0.,
        uv: uv[0],
    };
    let b = SplineSample {
        fraction: 1.,
        uv: uv[1],
    };
    let mut trace = Trace {
        net,
        across,
        prepared: &prepared,
        id: co.edge,
        tol,
        error,
        samples: vec![a],
    };
    gap = gap.max(trace.check(a, b, 12, work)?);
    Ok((
        SplineTrace {
            coedge: co,
            samples: trace.samples.into_boxed_slice(),
        },
        gap,
    ))
}

struct Trace<'a> {
    net: &'a NurbsSurface,
    prepared: &'a PreparedNurbsEnclosure<'a>,
    id: EdgeId,
    across: usize,
    tol: f64,
    error: f64,
    samples: Vec<SplineSample>,
}

impl Trace<'_> {
    fn check(
        &mut self,
        a: SplineSample,
        b: SplineSample,
        depth: u8,
        work: &mut Work<'_>,
    ) -> Result<f64, Error> {
        let [u, v] = self.net.orders().map(|x| x as usize);
        let curve = work.left.rows(self.prepared.order())?;
        let surface = work.right.rows(u.checked_mul(v).ok_or(Error::Limit)?)?;
        let gap = self.prepared.surface_segment_gap_upper(
            self.net,
            [a.fraction, b.fraction],
            [a.uv, b.uv],
            [curve, surface],
            || work.budget.enclosure(),
        )?;
        let gap = if self.error == 0. {
            gap
        } else {
            (gap + self.error).next_up()
        };
        if gap <= self.tol {
            self.samples.push(b);
            return Ok(gap);
        }
        let refuse = Error::Correspondence(self.id);
        if depth == 0 {
            return Err(refuse);
        }
        let fraction = a.fraction.midpoint(b.fraction);
        let p = self
            .prepared
            .enclose([fraction; 2], curve, || work.budget.enclosure())?
            .midpoint();
        let mut uv = core::array::from_fn(|k| a.uv[k].midpoint(b.uv[k]));
        // A tangent-plane solve proposes a midpoint only. The two child
        // proofs still have to cover the original edge without a gap.
        let [m, n] = self.net.orders().map(u64::from);
        let cost = 128_u64
            .saturating_add(m.saturating_mul(n.saturating_pow(2)))
            .saturating_add(3_u64.saturating_mul(m.saturating_pow(2)));
        for _ in 0..8 {
            if !work.budget.enclosures(cost) {
                return Err(Error::Limit);
            }
            let s = self.net.evaluation(uv).ok_or(Error::Numeric)?;
            let r = sub(p, s.point);
            let (x, y, z) = (dot(s.du, s.du), dot(s.du, s.dv), dot(s.dv, s.dv));
            let (h, k) = (dot(s.du, r), dot(s.dv, r));
            let previous = uv;
            for (i, step) in [h * z - k * y, k * x - h * y].into_iter().enumerate() {
                let [lo, hi] = self.net.domain()[i];
                uv[i] = (uv[i] + step / (x * z - y * y)).clamp(lo, hi);
            }
            if uv == previous {
                break;
            }
        }
        let axis = self.across;
        if !(a.uv[axis].min(b.uv[axis]) < uv[axis] && uv[axis] < a.uv[axis].max(b.uv[axis])) {
            return Err(refuse);
        }
        let mid = SplineSample { fraction, uv };
        Ok(self
            .check(a, mid, depth - 1, work)?
            .max(self.check(mid, b, depth - 1, work)?))
    }
}
