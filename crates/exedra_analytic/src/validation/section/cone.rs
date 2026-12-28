// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Cut a regular cone band in azimuth. Never infer a rectangle from the
//! face bounds. Both height limits come from the actual rim uses.

use super::{
    BoundaryValidationPolicy, Region, SectionContactError, SectionContacts,
    turn::{self, Input, Turn},
};
use crate::{
    body::{Body, FaceId},
    geometry::{Surface, intersection::plane_cone},
    query::section::{ConicalSection, Sweep},
};

pub(super) fn clip<'s, F, E>(
    body: &Body<F, E>,
    pair: [FaceId; 2],
    input: Input<'_>,
    policy: &BoundaryValidationPolicy,
    sweep: &'s mut Sweep,
) -> Option<ConicalSection<'s>> {
    let Input { slot, plane, band } = input;
    let id = pair[slot];
    let Surface::Plane(p) = &body.faces()[id.index()].surface else {
        return None;
    };
    let wall = &body.faces()[pair[1 - slot].index()].surface;
    let Surface::Cone(c) = wall else {
        return None;
    };
    let support = plane_cone(p, c)?;
    let [lo, hi] = band.boundaries.map(|rim| rim.coefficients()[0]);
    let radii = [c.radius_at(lo)?, c.radius_at(hi)?];
    let scale = p
        .frame()
        .rows
        .into_iter()
        .chain(c.frame().rows)
        .map(|r| r[3].abs())
        .chain([lo.abs(), hi.abs(), c.radius()])
        .chain(radii)
        .fold(1., f64::max);
    let clearance = policy.max_gap + band.max_gap + 1024. * f64::EPSILON * scale;
    let radius = radii[0].min(radii[1]);
    // The weight is normalized by 1 + |slope|. On the bounded
    // band its absolute value is |radial| / radius. Refuse a cut
    // indistinguishable from a generator or the pole at this scale.
    if radius <= clearance || support.radial.abs() <= clearance {
        return None;
    }
    let turn = Turn {
        band,
        chart: support.chart,
        weight: support.weight,
        rims: [lo, hi].map(|v| core::array::from_fn(|j| support.height[j] - support.weight[j] * v)),
        phase: 0.,
        sense: 1.,
        clearance,
        angular: clearance / radius + 1024. * f64::EPSILON,
        gap: policy.chart_separation.max(2. * clearance),
    };
    let spans = turn.clip(body, id, plane, slot, sweep)?;
    // Near a parallel generator, dividing by the weight can magnify
    // rounding even when the order of the roots was well determined.
    for span in spans {
        for end in span.ends {
            let [[x, y], uv] = support.parameters(end.parameter)?;
            let a = p.frame().transform_point([x, y, 0.]);
            let b = wall.evaluate(uv)?.point;
            let residual = exedra_math::norm(exedra_math::sub(a, b));
            if !residual.is_finite() || residual > policy.max_gap {
                return None;
            }
        }
    }
    Some(ConicalSection { support, spans })
}

impl<F, E> SectionContacts<'_, F, E> {
    /// Intersect a polygonal plane face with a rectangular cone chart.
    /// The wall can be a full turn with a shared seam or a sector. Holes
    /// and multiple disjoint arcs are supported. The result borrows
    /// reusable query scratch and leaves topology unchanged.
    ///
    /// Returns `Ok(None)` for unsupported trims, apex cuts, grazing roots
    /// or uncertain event order. A completed miss has an empty span slice.
    /// The budget pays one unit plus one per planar edge on supported pairs.
    ///
    /// # Errors
    /// Rejects invalid or repeated faces and insufficient work before clipping.
    pub fn conical_section(
        &mut self,
        pair: [FaceId; 2],
    ) -> Result<Option<ConicalSection<'_>>, SectionContactError> {
        let Some(input) =
            turn::input(
                pair,
                &self.regions,
                &mut self.remaining,
                |region| match region {
                    Region::Cone(w) => w.band.as_deref(),
                    _ => None,
                },
            )?
        else {
            return Ok(None);
        };
        Ok(clip(self.body, pair, input, &self.policy, &mut self.sweep))
    }
}
