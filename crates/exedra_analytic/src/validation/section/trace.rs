// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Whole-section evidence from a common native edge. Incidence supplies
//! the candidate. A geometric bound must exclude other branches.

use super::{Region, SectionContact};
use crate::{
    body::{Body, EdgeId, FaceId, LoopTrims, TrimCurve},
    geometry::{Coverage, Curve, ParameterRange, Surface, section_stretch},
};
use alloc::{vec, vec::Vec};

#[derive(Debug)]
pub(super) struct Trace {
    pub pair: [FaceId; 2],
    pub contact: SectionContact,
}

pub(super) fn prepare<F, E>(
    body: &Body<F, E>,
    regions: &[Region],
    trims: &[Option<&LoopTrims>],
    gap: f64,
) -> Vec<Trace> {
    let planes = regions.iter().any(|r| matches!(r, Region::Plane(_)));
    let cones = regions.iter().any(|r| matches!(r, Region::Cone(_)));
    let cylinders = regions.iter().any(|r| matches!(r, Region::Cylinder(_)));
    if !(planes && (cones || cylinders) || cones && cylinders) {
        return Vec::new();
    }
    // Local validation guarantees exactly two uses per regular edge.
    // On the second use, retain the support opposite the wall and
    // count this candidate once, irrespective of face order.
    let mut supports = vec![None::<FaceId>; body.edges().len()];
    let mut candidates = 0;
    for (i, region) in regions.iter().enumerate() {
        let id = FaceId(crate::usize_to_u32(i));
        for l in &body.faces()[i].loops {
            for co in &body.loops()[l.index()].coedges {
                let owner = &mut supports[co.edge.index()];
                let Some(first) = *owner else {
                    *owner = Some(id);
                    continue;
                };
                use Region::{Cone, Cylinder, Plane};
                *owner = match (&regions[first.index()], region) {
                    (Plane(_), Cone(_) | Cylinder(_)) | (Cone(_), Cylinder(_)) => Some(first),
                    (Cone(_) | Cylinder(_), Plane(_)) | (Cylinder(_), Cone(_)) => Some(id),
                    _ => None,
                };
                candidates += usize::from(owner.is_some());
            }
        }
    }
    let mut traces = Vec::with_capacity(candidates);
    for (i, region) in regions.iter().enumerate() {
        if !matches!(region, Region::Cone(_) | Region::Cylinder(_)) {
            continue;
        }
        let wall = FaceId(crate::usize_to_u32(i));
        for l in &body.faces()[i].loops {
            let Some(record) = trims[l.index()] else {
                continue;
            };
            for (co, trim) in body.loops()[l.index()].coedges.iter().zip(&record.curves) {
                let Some(other) = supports[co.edge.index()] else {
                    continue;
                };
                if other == wall {
                    continue;
                }
                if let Some(contact) = trace(body, other, wall, co.edge, trim, trims, gap) {
                    traces.push(Trace {
                        pair: [other.min(wall), other.max(wall)],
                        contact,
                    });
                }
            }
        }
    }
    traces.sort_unstable_by_key(|t| t.pair);
    traces
}

// Endpoints prove coverage by continuity. Charge for any uncovered
// domain slack in physical units before applying the projection bound.
fn slack(x: f64, y: f64, range: ParameterRange) -> Option<f64> {
    let (lo, hi) = (x.min(y), x.max(y));
    let [a, b] = range.bounds();
    let slack = 256. * f64::EPSILON * a.abs().max(b.abs()).max(1.);
    (lo <= a + slack && hi >= b - slack && hi - lo > 2. * slack).then_some(2. * slack)
}

fn trace<F, E>(
    body: &Body<F, E>,
    other: FaceId,
    w: FaceId,
    edge: EdgeId,
    trim: &TrimCurve,
    trims: &[Option<&LoopTrims>],
    gap: f64,
) -> Option<SectionContact> {
    let face = &body.faces()[w.index()];
    let neighbor = &body.faces()[other.index()];
    if !matches!(
        trim,
        TrimCurve::Line { .. } | TrimCurve::ProjectedRim { .. }
    ) {
        return None;
    }
    let (curve, range) = body.edge(edge)?.regular()?;
    let [a, b] = [trim.evaluate(0.)?, trim.evaluate(1.)?];
    let (radius, slope) = match &face.surface {
        Surface::Cylinder(c) => (c.radius(), 0.),
        Surface::Cone(c) => {
            let [lo, hi] = face.domain.v.bounds();
            (c.radius_at(lo)?.max(c.radius_at(hi)?), c.slope().abs())
        }
        _ => return None,
    };
    let contact = if matches!(curve, Curve::Line(_)) {
        SectionContact::SharedEdge(edge)
    } else {
        SectionContact::SharedRim(edge)
    };
    let wall_gap = trim.correspondence_bound(&face.surface, curve, range)?;
    let support_gap = if matches!(neighbor.surface, Surface::Cone(_)) {
        // Both trims refer to the same parameter on the native edge.
        // Consult the actual cone use, including its correspondence error.
        let trim = neighbor.loops.iter().find_map(|l| {
            let i = body.loops()[l.index()]
                .coedges
                .iter()
                .position(|co| co.edge == edge)?;
            trims[l.index()]?.curves.get(i)
        })?;
        trim.correspondence_bound(&neighbor.surface, curve, range)?
    } else {
        crate::body::support_gap(curve, range, &neighbor.surface)
    };
    let scale = neighbor
        .surface
        .frame()
        .rows
        .into_iter()
        .chain(face.surface.frame().rows)
        .map(|r| r[3].abs())
        .chain(face.domain.v.bounds().map(f64::abs))
        .fold(radius.max(1.), f64::max);
    let roundoff = 1024. * f64::EPSILON * scale;
    // Project the wall point and its native edge point onto a common
    // section plane along the same chord or generator. The first lands on the section.
    // This oblique projection has operator norm 1 / |normal · direction|
    // for unit vectors. Moving the edge point to its projection costs at
    // most support_gap * stretch. Its offset from the wall is paid once.
    let residual = support_gap + wall_gap + roundoff;
    let accepts =
        |stretch: f64, travel: f64| ((residual + 2. * travel) * stretch <= gap).then_some(contact);
    match &neighbor.surface {
        Surface::Cone(cone) => {
            let Surface::Cylinder(cylinder) = &face.surface else {
                return None;
            };
            let du = slack(a[0], b[0], face.domain.u)?;
            accepts(crate::geometry::cone_stretch(cone, cylinder)?, du * radius)
        }
        Surface::Plane(support) => {
            // At equal azimuth compare along a generator. If the trace
            // ends early, either the planar outline or the finite height
            // of the wall may exclude the remaining generators.
            let azimuth = || {
                if a[0] == b[0] {
                    return None;
                }
                let stretch =
                    section_stretch(support, &face.surface, face.domain, Coverage::Azimuth)?;
                if let Some(du) = slack(a[0], b[0], face.domain.u) {
                    return accepts(stretch, du * radius);
                }
                let angles = [a[0], b[0]];
                // For each incident circle scan at most the outer planar loop.
                // Together these scans fit the per-face n² arrangement bound.
                if matches!(curve, Curve::Circle(_))
                    && let Some(distance) = crate::geometry::angular_slack(
                        support,
                        &face.surface,
                        face.domain,
                        angles,
                        |projection| super::outline::minimum(body, other, trims, projection),
                    )
                    && let Some(hit) = accepts(stretch, distance)
                {
                    return Some(hit);
                }
                // Use half of the remaining budget to propose the sectors.
                // Verify the actual travel, including rounding at both ends.
                let allowance = (gap / stretch - residual) * 0.25;
                if allowance <= 0. {
                    return None;
                }
                let travel = crate::geometry::sector_slack(
                    support,
                    &face.surface,
                    face.domain,
                    angles,
                    allowance,
                    residual,
                )?;
                accepts(stretch, travel)
            };
            azimuth().or_else(|| {
                // A trace can stop short of a wall end when the other face
                // stops first. Account for any uncovered height on either end
                // before comparing chords at the same height.
                let dv = if let Some(dv) = slack(a[1], b[1], face.domain.v) {
                    dv
                } else {
                    if a[1] == b[1] {
                        return None;
                    }
                    let [lo, hi] = crate::geometry::common_heights(
                        (&neighbor.surface, neighbor.domain),
                        (&face.surface, face.domain),
                        [a, b],
                    )?;
                    let missing = (a[1].min(b[1]) - lo)
                        .max(hi - a[1].max(b[1]))
                        .max(0.)
                        .next_up();
                    if missing > gap {
                        return None;
                    }
                    missing
                };
                let angles = trim.bounds()?[0];
                let stretch = section_stretch(
                    support,
                    &face.surface,
                    face.domain,
                    Coverage::Height {
                        angles,
                        plane_domain: neighbor.domain,
                    },
                )?;
                accepts(stretch, dv * (1. + slope))
            })
        }
        _ => None,
    }
}
