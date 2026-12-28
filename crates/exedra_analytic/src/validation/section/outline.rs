// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::SectionContact;
use crate::{
    body::{Body, Edge, FaceId, LoopId, LoopTrims, TrimCurve, VertexId},
    geometry::{Curve, PlaneProjection, VertexBound},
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
pub(super) struct VertexQuery {
    ids: Vec<VertexId>,
    bound: VertexBound,
}

impl VertexQuery {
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
        let id = only_common_vertex(body, faces, &mut self.ids)?;
        let vertex = body.vertices()[id.index()];
        self.bound.clear();
        for (slot, face_id) in faces.into_iter().enumerate() {
            let face = &body.faces()[face_id.index()];
            for &ring in &face.loops {
                visit(body, face_id, ring, trims, |edge, trim| {
                    if edge.start == id && edge.end == id {
                        return None;
                    }
                    let (curve, range) = edge.regular()?;
                    let error = trim.correspondence_bound(&face.surface, curve, range)?;
                    self.bound.push(curve, range, vertex, slot == 1, error)
                })?;
            }
        }
        self.bound.isolated(gap)?;
        Some(SectionContact::SharedVertex(id))
    }
}

// Each closed loop visits a vertex once as the start of a coedge.
// Reject multiple common sites and repeated occurrences on either face.
fn only_common_vertex<F, E>(
    body: &Body<F, E>,
    faces: [FaceId; 2],
    scratch: &mut Vec<VertexId>,
) -> Option<VertexId> {
    let vertices = |id: FaceId| {
        body.faces()[id.index()]
            .loops
            .iter()
            .flat_map(|l| body.loops()[l.index()].coedges.iter())
            .map(|co| {
                let edge = &body.edges()[co.edge.index()];
                if co.reversed { edge.end } else { edge.start }
            })
    };
    scratch.clear();
    scratch.extend(vertices(faces[0]));
    scratch.sort_unstable();
    let mut common = vertices(faces[1]).filter(|v| scratch.binary_search(v).is_ok());
    let id = common.next()?;
    (common.next().is_none() && scratch.iter().filter(|&&v| v == id).count() == 1).then_some(id)
}
