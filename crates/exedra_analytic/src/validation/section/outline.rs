// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use crate::{
    body::{Body, FaceId, LoopTrims, TrimCurve},
    geometry::{Curve, PlaneProjection},
    validation::inferred_planar_trim,
};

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
    for (i, co) in body.loops()[outer.index()].coedges.iter().enumerate() {
        let inferred;
        let curve = if let Some(record) = trims[outer.index()] {
            &record.curves[i]
        } else {
            let edge = body.edge(co.edge)?;
            if matches!(edge.regular()?.0, Curve::Nurbs(_)) {
                return None;
            }
            inferred = inferred_planar_trim(&face.surface, edge)?;
            &inferred
        };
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
    }
    minimum.is_finite().then_some(minimum)
}
