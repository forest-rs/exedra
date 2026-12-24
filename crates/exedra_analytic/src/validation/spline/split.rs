// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! One loop with several source edges along one or more natural sides.

use super::*;
use alloc::vec::Vec;
use exedra_curves::enclosure::{EnclosureScratch, SourceRange};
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
        let mut found = false;
        for (k, pair) in endpoints.iter().enumerate() {
            let gap = distance(pair[usize::from(inverted(k, sense))], point)?;
            if gap <= tol {
                if found || starts[k].replace(i).is_some() {
                    return Err(Error::Corners(co.edge));
                }
                found = true;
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
fn project(curve: &Curve, point: Point, work: &mut SourceBudget) -> Result<f64, Error> {
    let Curve::Nurbs(n) = curve else {
        return Err(Error::Input);
    };
    let source = n.curve();
    let c = source.view();
    let [lo, hi] = c.domain();
    let order = u64::from(source.order());
    // Charge the knot scan, four probes per span and twelve damped
    // tangent steps. Position uses a de Boor triangle, the derivative
    // also extracts the Bezier controls. Include the knot searches.
    let sample = order.saturating_pow(2).saturating_add(64);
    let probes = (source.knots().len() as u64)
        .saturating_mul(4)
        .saturating_add(50);
    let bound = probes.saturating_mul(sample).saturating_add(
        12_u64
            .saturating_mul(order.saturating_add(2))
            .saturating_mul(sample),
    );
    if !work.enclosures(bound) {
        return Err(Error::Limit);
    }
    let mut best = (f64::INFINITY, lo);
    let mut consider = |t| {
        let d = distance_squared(c.evaluate(t), point);
        if d < best.0 {
            best = (d, t);
        }
    };
    consider(hi);
    for knots in source.knots().windows(2) {
        let a = knots[0];
        let b = knots[1];
        if a < b {
            for j in 0..4 {
                consider(a + (b - a) * (f64::from(j) * 0.25));
            }
        }
    }
    for _ in 0..12 {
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
    Ok(best.1)
}

pub(super) fn validate<E>(
    surface: &NurbsSurface,
    sense: Sense,
    vertices: &[Point],
    edges: &[Edge<E>],
    chain: &[Coedge],
    policy: &BoundaryValidationPolicy,
) -> Result<SplineBoundary, Error> {
    let n = chain.len();
    if n > policy.max_coedges || n > policy.max_pair_tests / 4 {
        return Err(Error::Limit);
    }
    let tol = policy.max_gap;
    let (starts, mut max_gap) = starts(
        &side_endpoints(surface)?,
        sense,
        vertices,
        edges,
        chain,
        tol,
    )?;
    let step = if sense == Sense::Forward { 1 } else { 3 };
    // The four directed distances must cover the chain exactly once.
    // A different corner order would traverse it two or three times.
    let counts = core::array::from_fn::<_, 4, _>(|k| (starts[(k + step) % 4] + n - starts[k]) % n);
    if counts.iter().sum::<usize>() != n {
        return Err(Error::Layout);
    }
    let limit = policy.max_pair_tests;
    let mut work = SourceBudget::new(limit, limit as u64);
    let mut sides = [const { SplineSide::Seam }; 4];
    for (k, curve) in sections(surface)?.iter().enumerate() {
        let backwards = inverted(k, sense);
        let [lo, hi] = surface.domain()[k % 2];
        let [mut start, last] = if backwards { [hi, lo] } else { [lo, hi] };
        if counts[k] == 1 {
            let co = chain[starts[k]];
            let gap = whole_side(curve, backwards, co, edges, vertices, tol, &mut work)?;
            max_gap = max_gap.max(gap);
            sides[k] = SplineSide::Edge(co);
            continue;
        }
        let mut prepared = gap::prepare(curve, None, false, &mut work)?;
        let mut spans = Vec::with_capacity(counts[k]);
        let mut scratch = EnclosureScratch::new(prepared.order())?;
        for i in 0..counts[k] {
            let co = chain[(starts[k] + i) % n];
            let id = co.edge;
            let edge = &edges[id.index()];
            let (source, range) = edge.regular().ok_or(Error::Edge(id))?;
            let points = [vertices[edge.start.index()], vertices[edge.end.index()]];
            let vertex = points[usize::from(!co.reversed)];
            let cut = i + 1 < counts[k];
            let end = if cut {
                project(curve, vertex, &mut work)?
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
            if cut {
                let t = if co.reversed { 0. } else { 1. };
                let gap = prepared
                    .enclose([t, t], &mut scratch, || work.enclosure())?
                    .distance_bounds(vertex)?[1];
                if gap > tol {
                    return Err(Error::Corners(id));
                }
                max_gap = max_gap.max(gap);
            }
            let gap = gap::piece(&prepared, None, source, range, points, tol, &mut work)?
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
    Ok(SplineBoundary { sides, max_gap })
}
