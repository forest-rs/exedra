// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Place a seam without moving either authored circle start.

use super::*;
use core::f64::consts::TAU;
use exedra_analytic::body::{CircularBandError as Error, FaceId};

pub(super) struct Split {
    head: EdgeId,
    pub(super) tail: EdgeId,
    cut: f64,
}

impl Reader {
    pub(super) fn band(
        &mut self,
        surface: Surface,
        sense: Sense,
        mut rims: [Coedge; 2],
        role: u64,
        inferred: bool,
    ) -> core::result::Result<(FaceId, EdgeId), Error> {
        let policy = ValidationPolicy {
            max_gap: self.max_gap,
        };
        let failed =
            match self
                .parts
                .push_circular_band(surface.clone(), sense, rims, role, role, &policy)
            {
                Err(Error::Correspondence(id)) if inferred => id,
                result => return result,
            };
        // The kernel takes the lower rim as its meridian. Retry only
        // when the upper rim is a full circle with a different start.
        let refuse = Error::Correspondence(failed);
        let chart = |co: Coedge| {
            let edge = &self.parts.edges[co.edge.index()];
            let (curve @ Curve::Circle(_), range) = edge.regular()? else {
                return None;
            };
            let TrimCurve::Line { start, end } = TrimCurve::from_conic(&surface, curve, range)?
            else {
                return None;
            };
            (range.bounds() == [0., TAU]).then_some((start, (end[0] - start[0]).signum()))
        };
        let upper = usize::from(rims[1].edge == failed);
        let (start, dir) = chart(rims[upper]).ok_or(refuse)?;
        let (lower, _) = chart(rims[1 - upper]).ok_or(refuse)?;
        let edge = &self.parts.edges[failed.index()];
        if start[1] <= lower[1] || self.splits.contains_key(&edge.role) {
            return Err(refuse);
        }
        let phase = (lower[0] - start[0]) * dir % TAU;
        let cut = if phase < 0. { phase + TAU } else { phase };
        if !(cut > 0. && cut < TAU) {
            return Err(refuse);
        }
        let curve = edge.regular().ok_or(refuse)?.0;
        let point = curve.evaluate(cut).ok_or(refuse)?.point;
        let vertex =
            VertexId(u32::try_from(self.parts.vertices.len()).map_err(|_| Error::Capacity)?);
        let tail = EdgeId(u32::try_from(self.parts.edges.len()).map_err(|_| Error::Capacity)?);
        let range = ParameterRange::new(cut, cut + TAU).map_err(|_| refuse)?;
        let source = edge.role;
        // Keep both whole circles until every face has been decoded.
        // The neighbor may use the original chart before or after this face.
        self.parts
            .edges
            .push(Edge::new(curve.clone(), range, vertex, vertex, source));
        self.parts.vertices.push(point);
        self.vertex_sources.push(source);
        self.splits.insert(
            source,
            Split {
                head: failed,
                tail,
                cut,
            },
        );
        rims[upper].edge = tail;
        self.parts
            .push_circular_band(surface, sense, rims, role, role, &policy)
    }

    pub(super) fn finish_rims(&mut self) -> Result<()> {
        if self.splits.is_empty() {
            return Ok(());
        }
        let parts = &mut self.parts;
        for (&source, split) in &self.splits {
            let [head, tail] = parts
                .edges
                .get_disjoint_mut([split.head.index(), split.tail.index()])
                .expect("distinct rim copies");
            head.end = tail.start;
            tail.end = head.start;
            for (edge, lo, hi) in [(head, 0., split.cut), (tail, split.cut, TAU)] {
                *edge.regular_mut().expect("circle").1 =
                    ParameterRange::new(lo, hi).map_err(|_| DataError {
                        source,
                        problem: Problem::Expected("interior rim split"),
                    })?;
            }
        }
        for record in &mut parts.trims {
            let uses = &mut parts.loops[record.loop_id.index()].coedges;
            let lookup = |co: &Coedge| {
                self.splits
                    .get(&parts.edges[co.edge.index()].role)
                    .filter(|s| co.edge == s.head || co.edge == s.tail)
            };
            let count = uses.iter().filter(|co| lookup(co).is_some()).count();
            if count == 0 {
                continue;
            }
            self.remaining = self.remaining.checked_sub(count).ok_or_else(|| DataError {
                source: self.loop_sources[record.loop_id.index()],
                problem: Problem::Expected("coedge budget"),
            })?;
            let mut coedges = Vec::with_capacity(uses.len() + count);
            let mut curves = Vec::with_capacity(uses.len() + count);
            for (co, trim) in uses.drain(..).zip(record.curves.drain(..)) {
                let Some(split) = lookup(&co) else {
                    coedges.push(co);
                    curves.push(trim);
                    continue;
                };
                // Canonical edge order starts at the authored vertex on
                // one face and the generated seam on the other. Reverse
                // traversal changes the order, never either trim's direction.
                let (ids, fraction) = if co.edge == split.head {
                    ([split.head, split.tail], split.cut / TAU)
                } else {
                    ([split.tail, split.head], (TAU - split.cut) / TAU)
                };
                let halves = split_trim(trim, fraction).ok_or_else(|| DataError {
                    source: parts.edges[co.edge.index()].role,
                    problem: Problem::Expected("splittable circular trim"),
                })?;
                let [a, b] = halves;
                let mut children = [(ids[0], a), (ids[1], b)];
                if co.reversed {
                    children.reverse();
                }
                for (edge, curve) in children {
                    coedges.push(Coedge { edge, ..co });
                    curves.push(curve);
                }
            }
            *uses = coedges;
            record.curves = curves;
        }
        Ok(())
    }
}

fn split_trim(mut a: TrimCurve, fraction: f64) -> Option<[TrimCurve; 2]> {
    let mut b = a.clone();
    match (&mut a, &mut b) {
        (TrimCurve::Line { end, .. }, TrimCurve::Line { start, .. }) => {
            let mid = core::array::from_fn(|i| start[i] + fraction * (end[i] - start[i]));
            *end = mid;
            *start = mid;
        }
        (TrimCurve::Harmonic { range: first, .. }, TrimCurve::Harmonic { range: second, .. }) => {
            let [lo, hi] = first.bounds();
            let mid = first.at(fraction)?;
            *first = ParameterRange::new(lo, mid).ok()?;
            *second = ParameterRange::new(mid, hi).ok()?;
        }
        _ => return None,
    }
    Some([a, b])
}
