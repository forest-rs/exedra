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
    ids: Vec<(VertexId, EdgeId)>,
    bound: ContactBound,
}

impl OutlineQuery {
    // A plane, cylinder or cone is ruled. Every interior point lies
    // between two boundary points along a ruling, so a convex bound
    // on the lifted outlines covers the entire trimmed face.
    pub(super) fn classify<F, E>(
        &mut self,
        body: &Body<F, E>,
        faces: [FaceId; 2],
        trims: &[Option<&LoopTrims>],
        gap: f64,
    ) -> Option<SectionContact> {
        let feature = shared_feature(body, faces, &mut self.ids)?;
        let contact = match feature {
            Feature::NoVertex => {
                let anchor = body.vertices()[self.ids.first()?.0.index()];
                self.bound.begin(anchor, None);
                SectionContact::Separated
            }
            Feature::Vertex(id) => {
                self.bound.begin(body.vertices()[id.index()], None);
                SectionContact::SharedVertex(id)
            }
            Feature::Edge(e) => {
                if let Some(contact) = super::planar::shared_line(body, faces, trims, e, gap) {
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

#[derive(Clone, Copy)]
enum Feature {
    NoVertex,
    Vertex(VertexId),
    Edge(EdgeId),
}

// Look at starts on one face and ends on the other. A shared edge
// is used in opposite directions, so the same lookup detects both
// shared vertices and paired edges. Refuse repeated or extra sites.
fn shared_feature<F, E>(
    body: &Body<F, E>,
    faces: [FaceId; 2],
    scratch: &mut Vec<(VertexId, EdgeId)>,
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
    scratch.extend(uses(faces[0], false));
    scratch.sort_unstable();
    let mut sites = [None; 2];
    let mut count = 0;
    let mut shared = None;
    for (v, edge) in uses(faces[1], true) {
        let i = scratch.partition_point(|&(u, _)| u < v);
        let Some(&(a, b)) = scratch.get(i) else {
            continue;
        };
        if a != v {
            continue;
        }
        if scratch.get(i + 1).is_some_and(|&(u, _)| u == v) || sites[0] == Some(v) {
            return None;
        }
        *sites.get_mut(count)? = Some(v);
        count += 1;
        if b == edge && shared.replace(edge).is_some() {
            return None;
        }
    }
    match (sites, shared) {
        ([None, None], None) => Some(Feature::NoVertex),
        ([Some(a), None], None) => Some(Feature::Vertex(a)),
        ([Some(a), Some(b)], Some(id)) => {
            let edge = body.edge(id)?;
            ((a == edge.start && b == edge.end) || (a == edge.end && b == edge.start))
                .then_some(Feature::Edge(id))
        }
        _ => None,
    }
}
