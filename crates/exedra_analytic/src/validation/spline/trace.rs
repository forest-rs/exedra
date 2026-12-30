// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Project spatial edge uses and bound their full paths in a spline chart.

use super::*;
use alloc::{vec, vec::Vec};
use exedra_curves::enclosure::PreparedNurbsEnclosure;
use exedra_math::{dot, sub};

pub(super) fn trace<E>(
    net: &NurbsSurface,
    co: Coedge,
    edge: &Edge<E>,
    vertices: &[Point],
    uv: [[f64; 2]; 2],
    across: Option<usize>,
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
                let Some((reference, error)) = curve.conic_reference(range, tol, work.budget)
                else {
                    return Err(if work.budget.refusal.is_some() {
                        Error::Limit
                    } else {
                        Error::Correspondence(co.edge)
                    });
                };
                segment = reference;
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
    across: Option<usize>,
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
        let bound = self.prepared.surface_segment_gap_within(
            self.net,
            [a.fraction, b.fraction],
            [a.uv, b.uv],
            self.tol,
            [curve, surface],
            || work.budget.enclosure(),
        )?;
        if let Some(gap) = bound {
            let gap = if self.error == 0. {
                gap
            } else {
                (gap + self.error).next_up()
            };
            if gap <= self.tol {
                self.samples.push(b);
                return Ok(gap);
            }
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
        let uv = core::array::from_fn(|k| a.uv[k].midpoint(b.uv[k]));
        // A tangent-plane solve proposes a midpoint only. The two child
        // proofs still have to cover the original edge without a gap.
        let (mut uv, residual_sq) = refine(self.net, p, uv, self.tol, work)?;
        if residual_sq > self.tol * self.tol
            && let Some((other, _)) = project(self.net, p, self.tol, None, work)?
        {
            uv = other;
        }
        if let Some(axis) = self.across
            && !(a.uv[axis].min(b.uv[axis]) < uv[axis] && uv[axis] < a.uv[axis].max(b.uv[axis]))
        {
            return Err(refuse);
        }
        let mid = SplineSample { fraction, uv };
        Ok(self
            .check(a, mid, depth - 1, work)?
            .max(self.check(mid, b, depth - 1, work)?))
    }
}

fn refine(
    net: &NurbsSurface,
    p: Point,
    mut uv: [f64; 2],
    tol: f64,
    work: &mut Work<'_>,
) -> Result<([f64; 2], f64), Error> {
    let [m, n] = net.orders().map(u64::from);
    let cost = 128_u64
        .saturating_add(m.saturating_mul(n.saturating_pow(2)))
        .saturating_add(3_u64.saturating_mul(m.saturating_pow(2)));
    let mut best = (uv, f64::INFINITY);
    for _ in 0..8 {
        if !work.budget.enclosures(cost) {
            return Err(Error::Limit);
        }
        let s = net.evaluation(uv).ok_or(Error::Numeric)?;
        let r = sub(p, s.point);
        let residual_sq = dot(r, r);
        // A tangent in a slow span can overshoot an entire fast span.
        // Backtrack within the same evaluation budget instead of
        // oscillating between the two clamps.
        if residual_sq >= best.1 {
            uv = core::array::from_fn(|k| uv[k].midpoint(best.0[k]));
            if uv == best.0 {
                break;
            }
            continue;
        }
        best = (uv, residual_sq);
        // Further iterations below this scale spend proof work on digits
        // that the subsequent interval test does not require.
        if residual_sq <= (tol / 32.) * (tol / 32.) {
            break;
        }
        let step = crate::geometry::tangent_step(&s, r).ok_or(Error::Numeric)?;
        let previous = uv;
        for (i, delta) in step.into_iter().enumerate() {
            let [lo, hi] = net.domain()[i];
            uv[i] = (uv[i] + delta).clamp(lo, hi);
        }
        if uv == previous {
            break;
        }
    }

    Ok(best)
}

// Start near a control with a similar spatial location. A Greville
// abscissa is a seed only, including at clamped ends. Check the proposed
// point independently before sharing it between the incident paths.
fn project(
    net: &NurbsSurface,
    p: Point,
    tol: f64,
    cut: Option<Cut>,
    work: &mut Work<'_>,
) -> Result<Option<([f64; 2], f64)>, Error> {
    if !work.budget.enclosures(net.points().len() as u64) {
        return Err(Error::Limit);
    }
    let mut best = f64::INFINITY;
    let mut index = 0;
    for (i, &q) in net.points().iter().enumerate() {
        let d = exedra_math::distance_squared(p, q);
        if d < best {
            best = d;
            index = i;
        }
    }
    let nv = net.dimensions()[1];
    let orders = net.orders();
    let seed = core::array::from_fn(|k| {
        let i = [index / nv, index % nv][k];
        if i == 0 && cut.is_some_and(|c| c.axis == k && c.upper) {
            return net.domain()[k][1];
        }
        let knots = &net.knots()[k][i + 1..i + orders[k] as usize];
        let [lo, hi] = net.domain()[k];
        (knots.iter().sum::<f64>() / f64::from(orders[k] - 1)).clamp(lo, hi)
    });
    let (mut uv, residual_sq) = refine(net, p, seed, tol, work)?;
    // The nearest control can lie across the cut. A solve that stalls
    // against the clamp can continue from the identical opposite point.
    if residual_sq > tol * tol
        && let Some(Cut { axis: k, .. }) = cut
    {
        let [lo, hi] = net.domain()[k];
        if uv[k] == lo || uv[k] == hi {
            uv[k] = if uv[k] == lo { hi } else { lo };
            uv = refine(net, p, uv, tol, work)?.0;
        }
    }
    let [u, v] = orders;
    let rows = work.left.rows(u.max(v) as usize)?;
    let gap = net
        .enclose(uv.map(|x| [x; 2]), rows, || work.budget.enclosure())?
        .distance_bounds(p)?[1];
    Ok((gap <= tol).then_some((uv, gap)))
}

#[derive(Clone, Copy)]
pub(super) struct Cut {
    pub axis: usize,
    pub upper: bool,
}

// A closed rail and a pole both have equal endpoints. Only identify
// opposite chart sides when their entire clamped control rows agree.
// Regularity still has to exclude poles on the other two sides.
pub(super) fn closed_axis(net: &NurbsSurface, work: &mut Work<'_>) -> Result<Option<usize>, Error> {
    let closed = side_endpoints(net)?.map(|[a, b]| a == b);
    let [nu, nv] = net.dimensions();
    let (axis, count, stride, offset) = match closed {
        [false, false, false, false] => return Ok(None),
        [true, false, true, false] => (0, nv, 1, (nu - 1) * nv),
        [false, true, false, true] => (1, nu, nv, nv - 1),
        _ => return Err(Error::Closure),
    };
    if !work.budget.enclosures(count as u64) {
        return Err(Error::Limit);
    }
    for i in 0..count {
        let a = i * stride;
        let b = a + offset;
        if net.points()[a] != net.points()[b] || net.weights().is_some_and(|w| w[a] != w[b]) {
            return Err(Error::Closure);
        }
    }
    Ok(Some(axis))
}

// A linear segment attains both coordinate extrema at its endpoints.
// Keeping one entire side clear excludes contacts through the cut,
// including between different rings.
pub(super) fn clearance(rings: &[Vec<SplineTrace>], axis: usize, [lo, hi]: [f64; 2]) -> f64 {
    let (mut min, mut max) = (hi, lo);
    for sample in rings.iter().flatten().flat_map(|t| &t.samples) {
        min = min.min(sample.uv[axis]);
        max = max.max(sample.uv[axis]);
    }
    (min - lo).max(hi - max).next_down()
}

pub(super) fn rings<E>(
    net: &NurbsSurface,
    sense: Sense,
    vertices: &[Point],
    edges: &[Edge<E>],
    loops: &[&BoundaryLoop],
    tol: f64,
    cut: Option<Cut>,
    work: &mut Work<'_>,
) -> Result<(Vec<Vec<SplineTrace>>, f64), Error> {
    let mut rings = Vec::with_capacity(loops.len());
    let mut gap = 0_f64;
    for (index, ring) in loops.iter().enumerate() {
        if ring.coedges.is_empty() {
            return Err(Error::Layout);
        }
        if !work.budget.enclosures(ring.coedges.len() as u64) {
            return Err(Error::Limit);
        }
        let mut traces = Vec::with_capacity(ring.coedges.len());
        let vertex = |co: Coedge, work: &mut Work<'_>| {
            let edge = &edges[co.edge.index()];
            let p = vertices[if co.reversed { edge.end } else { edge.start }.index()];
            project(net, p, tol, cut, work)?.ok_or(Error::Corners(co.edge))
        };
        let (origin, g) = vertex(ring.coedges[0], work)?;
        gap = gap.max(g);
        let mut start = origin;
        for (i, &co) in ring.coedges.iter().enumerate() {
            let end = if let Some(&next) = ring.coedges.get(i + 1) {
                let (uv, g) = vertex(next, work)?;
                gap = gap.max(g);
                uv
            } else {
                origin
            };
            let (path, g) = trace(
                net,
                co,
                &edges[co.edge.index()],
                vertices,
                [start, end],
                None,
                tol,
                work,
            )?;
            start = end;
            traces.push(path);
            gap = gap.max(g);
        }
        // Preserve the local sense check even when no side follows the
        // rectangle. Simplicity and nesting need the later profile check.
        let area = traces
            .iter()
            .flat_map(|t| t.samples.windows(2))
            .map(|w| {
                let [x, y] = w[0].uv;
                let [u, v] = w[1].uv;
                (x - origin[0]) * (v - origin[1]) - (y - origin[1]) * (u - origin[0])
            })
            .sum::<f64>();
        let sign = if index == 0 {
            sense.sign()
        } else {
            -sense.sign()
        };
        if !area.is_finite() || area * sign <= 0. {
            return Err(Error::Layout);
        }
        rings.push(traces);
    }
    Ok((rings, gap))
}
