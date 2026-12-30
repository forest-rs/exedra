// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! One loop with several source edges along one or more natural sides.

use super::*;
use alloc::vec::Vec;
use exedra_curves::enclosure::SourceRange;
use exedra_math::{distance_squared, dot, sub};

// Locate each corner once. Coincident positions never connect distinct
// vertices and an ambiguous corner never starts a combinatorial search.
fn starts<E>(
    endpoints: &[[Point; 2]; 4],
    sense: Sense,
    vertices: &[Point],
    edges: &[Edge<E>],
    chain: &[Coedge],
    tol: f64,
) -> Result<([usize; 4], f64), Error> {
    let mut starts = [None; 4];
    let mut ids = Vec::with_capacity(chain.len());
    let mut max_gap = 0_f64;
    for (i, &co) in chain.iter().enumerate() {
        let edge = edges.get(co.edge.index()).ok_or(Error::Edge(co.edge))?;
        let prev = chain[if i == 0 { chain.len() - 1 } else { i - 1 }];
        let before = edges.get(prev.edge.index()).ok_or(Error::Edge(prev.edge))?;
        let id = if co.reversed { edge.end } else { edge.start };
        let incoming = if prev.reversed {
            before.start
        } else {
            before.end
        };
        if id != incoming {
            return Err(Error::Edge(prev.edge));
        }
        let &point = vertices.get(id.index()).ok_or(Error::Edge(co.edge))?;
        ids.push((id, co.edge));
        let mut found = None;
        for (k, pair) in endpoints.iter().enumerate() {
            let corner = pair[usize::from(inverted(k, sense))];
            let gap = distance(corner, point)?;
            if gap <= tol {
                // One vertex may stand for both corners of a pole.
                // Never merge two different corners within tolerance.
                if found.is_some_and(|p| p != corner) || starts[k].replace(i).is_some() {
                    return Err(Error::Corners(co.edge));
                }
                found = Some(corner);
                max_gap = max_gap.max(gap);
            }
        }
    }
    // With distinct start vertices, a connected cycle of length > 2
    // cannot repeat an edge in either direction.
    ids.sort_unstable();
    for pair in ids.windows(2) {
        if pair[0].0 == pair[1].0 {
            return Err(Error::Edge(pair[1].1));
        }
    }
    let [Some(a), Some(b), Some(c), Some(d)] = starts else {
        return Err(Error::Layout);
    };
    Ok(([a, b, c, d], max_gap))
}

// Only propose a cut. The caller checks the vertex against the enclosed
// point and proves both neighboring pieces over their full intervals.
pub(super) fn project(
    curve: &Curve,
    point: Point,
    tol: f64,
    work: &mut Work<'_>,
) -> Result<Option<f64>, Error> {
    let Curve::Nurbs(n) = curve else {
        return Err(Error::Input);
    };
    let source = n.curve();
    let c = source.view();
    let [lo, hi] = c.domain();
    let order = u64::from(source.order());
    // A span can only reach a vertex if the control hull intersects
    // its tolerance box. Charge probes only on those spans. In particular
    // a long helical rail need not be evaluated once per turn per vertex.
    let sample = order.saturating_pow(2).saturating_add(64);
    let mut best = (f64::INFINITY, lo);
    let mut consider = |t| {
        let d = distance_squared(c.evaluate(t), point);
        if d < best.0 {
            best = (d, t);
        }
    };
    let n = source.order() as usize;
    for k in n - 1..source.points().len() {
        if !work.budget.enclosures(1 + order) {
            return Err(Error::Limit);
        }
        let a = source.knots()[k];
        let b = source.knots()[k + 1];
        if a >= b {
            continue;
        }
        let hull = &source.points()[k + 1 - n..=k];
        if (0..3).any(|i| {
            hull.iter().all(|p| p[i] < (point[i] - tol).next_down())
                || hull.iter().all(|p| p[i] > (point[i] + tol).next_up())
        }) {
            continue;
        }
        // A diagonal rail can pass the axis-aligned box test even when
        // the entire span is far from the vertex.
        if !work.budget.enclosures(order + 1) {
            return Err(Error::Limit);
        }
        if crate::geometry::hull_excludes_point(hull, point, tol) {
            continue;
        }
        if !work.budget.enclosures(5_u64.saturating_mul(sample)) {
            return Err(Error::Limit);
        }
        for j in 0..4 {
            consider(a + (b - a) * (f64::from(j) * 0.25));
        }
        consider(b);
    }
    if !best.0.is_finite() {
        return Ok(None);
    }
    for _ in 0..12 {
        if !work.budget.enclosures((order + 6).saturating_mul(sample)) {
            return Err(Error::Limit);
        }
        let e = c.evaluation(best.1);
        let delta = dot(sub(point, e.point), e.first) / dot(e.first, e.first);
        if !delta.is_finite() || delta == 0. {
            break;
        }
        let mut improved = false;
        for step in [1., 0.5, 0.25, 0.125] {
            let t = (best.1 + step * delta).clamp(lo, hi);
            let d = distance_squared(c.evaluate(t), point);
            if d < best.0 {
                best = (d, t);
                improved = true;
                break;
            }
        }
        if !improved {
            break;
        }
    }
    Ok(Some(best.1))
}

pub(super) fn validate<E>(
    surface: &NurbsSurface,
    sense: Sense,
    vertices: &[Point],
    edges: &[Edge<E>],
    chain: &[Coedge],
    policy: &BoundaryValidationPolicy,
    work: &mut Work<'_>,
) -> Result<SplineBoundary, Error> {
    let n = chain.len();
    if n > policy.max_coedges || n > policy.max_pair_tests / 4 {
        return Err(Error::Limit);
    }
    let tol = policy.max_gap;
    let corners = starts(
        &side_endpoints(surface)?,
        sense,
        vertices,
        edges,
        chain,
        tol,
    );
    let curves = sections(surface)?;
    let (starts, mut max_gap, strip) = match corners {
        Ok((starts, gap)) => (starts, gap, None),
        Err(Error::Layout) => {
            let layout = strip::layout(surface, &curves, sense, vertices, edges, chain, tol, work)?;
            (layout.starts, layout.gap, Some(layout))
        }
        Err(e) => return Err(e),
    };
    let step = if sense == Sense::Forward { 1 } else { 3 };
    // The four directed distances must cover the chain exactly once.
    // A different corner order would traverse it two or three times.
    let counts = core::array::from_fn::<_, 4, _>(|k| (starts[(k + step) % 4] + n - starts[k]) % n);
    if counts.iter().sum::<usize>() != n {
        return Err(Error::Layout);
    }
    let mut sides = [const { SplineSide::Seam }; 4];
    for (k, curve) in curves.iter().enumerate() {
        if counts[k] == 0 {
            if !constant_side(curve) {
                return Err(Error::Closure);
            }
            sides[k] = SplineSide::Pole;
            continue;
        }
        let backwards = inverted(k, sense);
        let [lo, hi] = surface.domain()[k % 2];
        let [mut start, mut last] = if backwards { [hi, lo] } else { [lo, hi] };
        if let Some(layout) = &strip {
            let i = starts[k];
            let j = starts[(k + step) % 4];
            let uv = [layout.uv[i], layout.uv[j]];
            let axis = k % 2;
            if axis == layout.across {
                let fixed = surface.domain()[1 - axis][usize::from(k == 1 || k == 2)];
                // At a collapsed rail both chart corners map to the same
                // vertex. Start each cut at its own corner and check the
                // whole path, including the segment incident to the pole.
                let point = |l: usize| {
                    let index = (i + l) % n;
                    let mut p = layout.uv[index];
                    if [k ^ 1, k ^ 3]
                        .into_iter()
                        .any(|r| counts[r] == 0 && starts[r] == index)
                    {
                        p[1 - axis] = fixed;
                    }
                    p
                };
                if (0..=counts[k]).any(|l| point(l)[1 - axis] != fixed) {
                    let mut traces = Vec::with_capacity(counts[k]);
                    for l in 0..counts[k] {
                        let co = chain[(i + l) % n];
                        let pair = [point(l), point(l + 1)];
                        let (trace, gap) = trace::trace(
                            surface,
                            co,
                            &edges[co.edge.index()],
                            vertices,
                            pair,
                            Some(axis),
                            tol,
                            work,
                        )?;
                        max_gap = max_gap.max(gap);
                        traces.push(trace);
                    }
                    sides[k] = SplineSide::Graph(traces.into_boxed_slice());
                    continue;
                }
            } else {
                start = uv[0][axis];
                last = uv[1][axis];
            }
        }
        if counts[k] == 1 && start.min(last) == lo && start.max(last) == hi {
            let co = chain[starts[k]];
            let gap = whole_side(curve, backwards, co, edges, vertices, tol, work)?;
            max_gap = max_gap.max(gap);
            sides[k] = SplineSide::Edge(co);
            continue;
        }
        let mut prepared = gap::prepare(curve, None, false, work)?;
        let mut spans = Vec::with_capacity(counts[k]);
        for i in 0..counts[k] {
            let co = chain[(starts[k] + i) % n];
            let id = co.edge;
            let edge = &edges[id.index()];
            let (source, range) = edge.regular().ok_or(Error::Edge(id))?;
            let points = [vertices[edge.start.index()], vertices[edge.end.index()]];
            let vertex = points[usize::from(!co.reversed)];
            let cut = i + 1 < counts[k];
            let end = if let Some(layout) = &strip {
                layout.uv[(starts[k] + i + 1) % n][k % 2]
            } else if cut {
                project(curve, vertex, tol, work)?.ok_or(Error::Corners(id))?
            } else {
                last
            };
            let advances = if backwards { start > end } else { start < end };
            if !advances || (cut && end == last) {
                return Err(Error::Corners(id));
            }
            prepared.set_traversal(SourceRange {
                parameters: if backwards {
                    [end, start]
                } else {
                    [start, end]
                },
                reversed: backwards != co.reversed,
            })?;
            if cut && strip.is_none() {
                let t = if co.reversed { 0. } else { 1. };
                let gap = work.endpoint_gap(&prepared, t, vertex)?;
                if gap > tol {
                    return Err(Error::Corners(id));
                }
                max_gap = max_gap.max(gap);
            }
            let gap = gap::piece(&prepared, None, source, range, points, tol, work)?
                .filter(|g| *g <= tol)
                .ok_or(Error::Correspondence(id))?;
            max_gap = max_gap.max(gap);
            spans.push(SplineSpan {
                coedge: co,
                parameters: [start, end],
            });
            start = end;
        }
        sides[k] = SplineSide::Split(spans.into_boxed_slice());
    }
    let boundary = SplineBoundary { sides, max_gap };
    if boundary.strip_separation(surface).is_some_and(|w| w <= 0.) {
        return Err(Error::Layout);
    }
    Ok(boundary)
}
