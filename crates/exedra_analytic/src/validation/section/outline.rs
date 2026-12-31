// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::SectionContact;
use crate::{
    body::{Body, Edge, EdgeId, FaceId, LoopId, LoopTrims, TrimCurve, VertexId},
    geometry::{ContactBound, Curve, PlaneProjection},
    validation::inferred_planar_trim,
};
use alloc::vec::Vec;

// A half-space containing the outer loop contains the whole planar
// region, even with holes. Never substitute the endpoints of an arc.
pub(super) fn minimum<F, E>(
    body: &Body<F, E>,
    id: FaceId,
    trims: &[Option<&LoopTrims>],
    projection: &PlaneProjection,
) -> Option<f64> {
    let face = &body.faces()[id.index()];
    let outer = *face.loops.first()?;
    let mut minimum = f64::INFINITY;
    visit(body, id, outer, trims, |_, curve| {
        let lo = match *curve {
            TrimCurve::Line { start, end } => projection.point(start).min(projection.point(end)),
            TrimCurve::Harmonic {
                origin,
                linear,
                cosine,
                sine,
                range,
            } if linear == [0.; 2] => projection.arc(origin, cosine, sine, range),
            _ => return None,
        };
        if !lo.is_finite() {
            return None;
        }
        minimum = minimum.min(lo);
        Some(())
    })?;
    minimum.is_finite().then_some(minimum)
}

pub(super) fn covers<F, E>(
    body: &Body<F, E>,
    id: FaceId,
    trims: &[Option<&LoopTrims>],
    limit: &crate::geometry::SectionLimit,
) -> Option<()> {
    let outer = *body.faces()[id.index()].loops.first()?;
    visit(body, id, outer, trims, |_, curve| {
        match curve {
            TrimCurve::Line { start, end } => limit.covers_hull(&[*start, *end]),
            TrimCurve::Nurbs { curve, .. } => limit.covers_hull(curve.points()),
            TrimCurve::Harmonic {
                origin,
                linear,
                cosine,
                sine,
                range,
            } if *linear == [0.; 2] => limit.covers_arc(*origin, *cosine, *sine, *range),
            _ => false,
        }
        .then_some(())
    })
}

pub(super) fn rim<F, E>(
    body: &Body<F, E>,
    id: FaceId,
    trims: &[Option<&LoopTrims>],
    limit: &crate::geometry::RimLimit,
) -> Option<()> {
    let outer = *body.faces()[id.index()].loops.first()?;
    visit(body, id, outer, trims, |_, curve| match *curve {
        TrimCurve::Line { start, end } => limit.line(start, end).then_some(()),
        TrimCurve::Harmonic {
            origin,
            linear,
            cosine,
            sine,
            range,
        } if linear == [0.; 2] => limit.arc(origin, cosine, sine, range),
        _ => None,
    })
}

fn visit<F, E>(
    body: &Body<F, E>,
    id: FaceId,
    ring: LoopId,
    trims: &[Option<&LoopTrims>],
    mut f: impl FnMut(&Edge<E>, &TrimCurve) -> Option<()>,
) -> Option<()> {
    for (i, co) in body.loops()[ring.index()].coedges.iter().enumerate() {
        let edge = body.edge(co.edge)?;
        let inferred;
        let trim = if let Some(record) = trims[ring.index()] {
            &record.curves[i]
        } else {
            // Implicit spline projection would allocate on every visit.
            if matches!(edge.regular()?.0, Curve::Nurbs(_)) {
                return None;
            }
            inferred = inferred_planar_trim(&body.faces()[id.index()].surface, edge)?;
            &inferred
        };
        f(edge, trim)?;
    }
    Some(())
}

#[derive(Default, Debug)]
pub(super) struct OutlineQuery {
    ids: Vec<(VertexId, Option<EdgeId>)>,
    bound: ContactBound,
}

impl OutlineQuery {
    // A plane, cylinder or cone is ruled. Every interior point lies
    // between two boundary points along a ruling, so a convex bound
    // on the lifted outlines covers the entire trimmed face. A spline
    // needs its complete control net instead.
    pub(super) fn classify<F, E>(
        &mut self,
        body: &Body<F, E>,
        faces: [FaceId; 2],
        trims: &[Option<&LoopTrims>],
        regions: &[super::Region],
        gap: f64,
    ) -> Option<SectionContact> {
        let feature = shared_feature(body, faces, &mut self.ids)?;
        let contact = match feature {
            Feature::Vertices => {
                let (support, roundoff) = crate::query::section::planar_support(body, faces)?;
                for (id, chart) in faces.into_iter().zip(support.charts()) {
                    for sign in [-1., 1.] {
                        let cut = VertexCut {
                            chart,
                            sign,
                            line: support.line(),
                            roundoff,
                            gap,
                            shared: &self.ids,
                        };
                        let outer = *body.faces()[id.index()].loops.first()?;
                        if visit(body, id, outer, trims, |edge, trim| {
                            cut.check(body, edge, trim)
                        })
                        .is_some()
                        {
                            return Some(SectionContact::MultipleSharedVertices);
                        }
                    }
                }
                return None;
            }
            Feature::NoVertex => {
                let anchor = body.vertices()[self.ids.first()?.0.index()];
                self.bound.begin(anchor, None);
                SectionContact::Separated
            }
            Feature::Vertex(id) => {
                self.bound.begin(body.vertices()[id.index()], None);
                SectionContact::SharedVertex(id)
            }
            Feature::Chain(_) => return spline_side(body, faces, regions, feature),
            Feature::Edge(e) => {
                if let Some(contact) = super::planar::shared_line(body, faces, trims, e, gap)
                    .or_else(|| super::trace::shared_wall_edge(body, faces, trims, e, gap))
                    .or_else(|| spline_side(body, faces, regions, feature))
                {
                    return Some(contact);
                }
                let edge = body.edge(e)?;
                let (Curve::Line(line), range) = edge.regular()? else {
                    return None;
                };
                self.bound
                    .begin(body.vertices()[edge.start.index()], Some((line, range)));
                SectionContact::SharedEdge(e)
            }
        };
        for (slot, face_id) in faces.into_iter().enumerate() {
            let face = &body.faces()[face_id.index()];
            if let crate::geometry::Surface::Spline(net) = &face.surface {
                self.bound.push_net(net, slot == 1)?;
                continue;
            }
            for &ring in &face.loops {
                visit(body, face_id, ring, trims, |edge, trim| {
                    if let Feature::Vertex(id) = feature
                        && edge.start == id
                        && edge.end == id
                    {
                        return None;
                    }
                    let (curve, range) = edge.regular()?;
                    let error = trim.correspondence_bound(&face.surface, curve, range)?;
                    self.bound.push(curve, range, slot == 1, error)
                })?;
            }
        }
        match feature {
            Feature::NoVertex => self.bound.separated(gap)?,
            _ => self.bound.isolated(gap)?,
        }
        Some(contact)
    }
}

fn spline_side<F, E>(
    body: &Body<F, E>,
    faces: [FaceId; 2],
    regions: &[super::Region],
    feature: Feature,
) -> Option<SectionContact> {
    use crate::geometry::Surface;
    for [a, b] in [faces, [faces[1], faces[0]]] {
        let super::Region::Spline { sides, .. } = &regions[a.index()] else {
            continue;
        };
        let Surface::Spline(net) = &body.faces()[a.index()].surface else {
            return None;
        };
        let other = &body.faces()[b.index()];
        for (side, rail) in sides.iter().enumerate() {
            let Some(rail) = rail else { continue };
            let count = rail.count.get() as usize;
            match feature {
                Feature::Edge(e) if count == 1 && e == rail.first => {}
                Feature::Chain(n) if count == n && paired_chain(body, [a, b], rail.first, n) => {}
                _ => continue,
            }
            if let Some(travel) =
                crate::geometry::side_distance((&other.surface, other.domain), net, side)
                && travel <= rail.allowance
            {
                return Some(if count > 1 {
                    SectionContact::SharedChain
                } else if matches!(body.edge(rail.first)?.regular()?.0, Curve::Line(_)) {
                    SectionContact::SharedEdge(rail.first)
                } else {
                    SectionContact::SharedRim(rail.first)
                });
            }
        }
    }
    None
}

// Admission keeps the rail in loop order. Its first edge and span count
// identify it without storing a second copy of either face loop.
fn paired_chain<F, E>(body: &Body<F, E>, faces: [FaceId; 2], first: EdgeId, count: usize) -> bool {
    let locate = |id: FaceId| {
        body.faces()[id.index()].loops.iter().find_map(|l| {
            let uses = &body.loops()[l.index()].coedges;
            let start = uses.iter().position(|co| co.edge == first)?;
            (count < uses.len()).then_some((uses, start))
        })
    };
    let [Some((a, i)), Some((b, j))] = faces.map(locate) else {
        return false;
    };
    a.iter()
        .cycle()
        .skip(i)
        .take(count)
        .zip(b.iter().rev().cycle().skip(b.len() - 1 - j))
        .all(|(x, y)| x.edge == y.edge && x.reversed != y.reversed)
}

#[derive(Clone, Copy)]
pub(super) enum Feature {
    NoVertex,
    Vertex(VertexId),
    Vertices,
    Edge(EdgeId),
    Chain(usize),
}

// Look at starts on one face and ends on the other. A shared edge
// is used in opposite directions, so the same lookup detects both
// shared vertices and paired edges. Refuse repeated or extra sites.
pub(super) fn shared_feature<F, E>(
    body: &Body<F, E>,
    faces: [FaceId; 2],
    scratch: &mut Vec<(VertexId, Option<EdgeId>)>,
) -> Option<Feature> {
    let uses = |id: FaceId, end: bool| {
        body.faces()[id.index()]
            .loops
            .iter()
            .flat_map(|l| body.loops()[l.index()].coedges.iter())
            .map(move |co| {
                let e = &body.edges()[co.edge.index()];
                (if co.reversed == end { e.start } else { e.end }, co.edge)
            })
    };
    scratch.clear();
    scratch.extend(uses(faces[0], false).map(|(v, e)| (v, Some(e))));
    scratch.sort_unstable();
    let mut matched = false;
    let mut shared = None;
    let mut count = 0;
    for (v, edge) in uses(faces[1], true) {
        let i = scratch.partition_point(|&(u, _)| u < v);
        let Some(&(a, b)) = scratch.get(i) else {
            continue;
        };
        if a != v {
            continue;
        }
        if scratch.get(i + 1).is_some_and(|&(u, _)| u == v) {
            return None;
        }
        // Mark the intersection in place. A second use of this
        // vertex on either face makes the correspondence ambiguous.
        let b = b?;
        scratch[i].1 = None;
        matched = true;
        if b == edge {
            shared = Some(edge);
            count += 1;
        }
    }
    if !matched {
        return Some(Feature::NoVertex);
    }
    scratch.retain(|(_, edge)| edge.is_none());
    if count > 1 {
        // An open chain with no extra shared vertices. The ordered edge
        // comparison still has to establish connectivity.
        return (scratch.len() == count + 1).then_some(Feature::Chain(count));
    }
    match (scratch.as_slice(), shared) {
        ([(id, _)], None) => Some(Feature::Vertex(*id)),
        (_, None) => Some(Feature::Vertices),
        ([(a, _), (b, _)], Some(id)) => {
            let (a, b) = (*a, *b);
            let edge = body.edge(id)?;
            ((a == edge.start && b == edge.end) || (a == edge.end && b == edge.start))
                .then_some(Feature::Edge(id))
        }
        _ => None,
    }
}

// For a point on the section line inside a bounded planar face, follow
// the negative transverse ray to its outer boundary. The along-line
// coordinate is unchanged. Enclosing the projections of *all* boundary
// points at or below zero therefore encloses the whole common section.
struct VertexCut<'a> {
    chart: crate::geometry::intersection::ChartLine,
    line: &'a crate::geometry::Line,
    sign: f64,
    roundoff: f64,
    gap: f64,
    shared: &'a [(VertexId, Option<EdgeId>)],
}

impl VertexCut<'_> {
    fn check<F, E>(&self, body: &Body<F, E>, edge: &Edge<E>, trim: &TrimCurve) -> Option<()> {
        use crate::geometry::intersection::axis::{self, Segment, Spline};
        use exedra_math::{add, norm, scale, sub};
        let project = |p| {
            let [x, y] = self.chart.point(p);
            [x, y * self.sign]
        };
        // The spline test below requires a full clamped range, so
        // both endpoints are available without evaluating its basis.
        let [a, b] = match trim {
            TrimCurve::Line { start, end } => [*start, *end],
            TrimCurve::Nurbs { curve, .. } => [*curve.points().first()?, *curve.points().last()?],
            _ => return None,
        }
        .map(project);
        // Pay for measured endpoint drift. Every other control must
        // stay strictly on the positive side outside this strip.
        let strip = self.roundoff + (-a[1]).max(-b[1]).max(0.);
        if !strip.is_finite() || strip > self.gap {
            return None;
        }
        let accepts = |h: axis::Hit| {
            let id = [edge.start, edge.end][h.end?];
            self.shared.binary_search_by_key(&id, |v| v.0).ok()?;
            let point = add(self.line.origin(), scale(self.line.direction(), h.x));
            let error = norm(sub(point, body.vertices()[id.index()]));
            (error + self.roundoff + h.uncertainty <= self.gap).then_some(())
        };
        match trim {
            TrimCurve::Line { .. } => match axis::segment([a, b], 0., strip)? {
                Segment::Miss => Some(()),
                Segment::Point(h) => accepts(h),
                Segment::Along => None,
            },
            TrimCurve::Nurbs { curve, range } => {
                let positive = |p| {
                    let q = project(p);
                    (q[1] >= -strip).then_some(q)
                };
                match axis::spline(curve, *range, positive, strip, strip)? {
                    Spline::Miss => Some(()),
                    Spline::Point(h) => accepts(h),
                    Spline::Ends([first, last]) => {
                        accepts(first)?;
                        accepts(last)
                    }
                }
            }
            _ => None,
        }
    }
}
