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
    let mut traces = Vec::new();
    if !regions
        .iter()
        .any(|r| matches!(r, Region::Cone(_) | Region::Cylinder(_)))
        || !regions.iter().any(|r| matches!(r, Region::Plane(_)))
    {
        return traces;
    }
    // Local validation already proved two opposite uses per regular
    // edge. Only a plane opposite a wall can contribute here.
    let mut planes = vec![None; body.edges().len()];
    for (i, region) in regions.iter().enumerate() {
        if matches!(region, Region::Plane(_)) {
            for l in &body.faces()[i].loops {
                for co in &body.loops()[l.index()].coedges {
                    planes[co.edge.index()] = Some(FaceId(crate::usize_to_u32(i)));
                }
            }
        }
    }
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
                let Some(plane) = planes[co.edge.index()] else {
                    continue;
                };
                if let Some(contact) = trace(body, plane, wall, co.edge, trim, trims, gap) {
                    traces.push(Trace {
                        pair: [plane.min(wall), plane.max(wall)],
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
    p: FaceId,
    w: FaceId,
    edge: EdgeId,
    trim: &TrimCurve,
    trims: &[Option<&LoopTrims>],
    gap: f64,
) -> Option<SectionContact> {
    let face = &body.faces()[w.index()];
    let planar = &body.faces()[p.index()];
    let plane = &planar.surface;
    let Surface::Plane(support) = plane else {
        return None;
    };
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
    // A common edge covering every azimuth can be compared along
    // generators. For a height-spanning edge compare horizontal chords.
    // Endpoint heights suffice even for a nonmonotone continuous trace.
    let (stretch, slack) = if let Some(du) = slack(a[0], b[0], face.domain.u) {
        (
            section_stretch(support, &face.surface, face.domain, Coverage::Azimuth)?,
            du * radius,
        )
    } else if matches!(curve, Curve::Circle(_)) && a[0] != b[0] {
        // For each incident arc scan at most the outer planar loop.
        // Together these scans fit the per-face n² arrangement bound.
        let stretch = section_stretch(support, &face.surface, face.domain, Coverage::Azimuth)?;
        let distance = crate::geometry::angular_slack(
            support,
            &face.surface,
            face.domain,
            [a[0], b[0]],
            |projection| super::outline::minimum(body, p, trims, projection),
        )?;
        (stretch, distance)
    } else {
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
                (plane, planar.domain),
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
        (
            section_stretch(
                support,
                &face.surface,
                face.domain,
                Coverage::Height { angles },
            )?,
            dv * (1. + slope),
        )
    };
    let contact = if matches!(curve, Curve::Line(_)) {
        SectionContact::SharedEdge(edge)
    } else {
        SectionContact::SharedRim(edge)
    };
    let wall_gap = trim.correspondence_bound(&face.surface, curve, range)?;
    let plane_gap = crate::body::support_gap(curve, range, plane);
    let scale = plane
        .frame()
        .rows
        .into_iter()
        .chain(face.surface.frame().rows)
        .map(|r| r[3].abs())
        .chain(face.domain.v.bounds().map(f64::abs))
        .fold(radius.max(1.), f64::max);
    let roundoff = 1024. * f64::EPSILON * scale;
    let offset = wall_gap + 2. * slack + roundoff;
    // Project the wall point and its native edge point onto the plane
    // along the same chord or generator. The first lands on the section.
    // This oblique projection has operator norm 1 / |normal · direction|
    // for unit vectors. Moving the edge point to its projection costs at
    // most plane_gap * stretch. Its offset from the wall is paid once.
    let error = (plane_gap + offset) * stretch;
    (error <= gap).then_some(contact)
}
