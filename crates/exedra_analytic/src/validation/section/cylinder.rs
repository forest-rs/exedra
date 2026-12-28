// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Clip a transverse ellipse in its own angle. The wall's native azimuth
//! may run backwards and its sector can straddle the ellipse seam.

use super::{BoundaryValidationPolicy, PlanarRegion, SectionContact as Contact, Wall, difference};
use crate::{
    body::{Body, EdgeId, FaceId, TrimCurve},
    geometry::{
        Cylinder, ParameterRange, Surface,
        intersection::{PlaneCylinderSection, SectionPolicy, plane_cylinder},
    },
    query::section::{CylindricalSection, Sweep},
};
use core::f64::consts::TAU;

pub(super) struct Cut<'a> {
    section: PlaneCylinderSection,
    band: &'a Wall,
    policy: &'a BoundaryValidationPolicy,
    margins: [[f64; 2]; 2],
    clearance: f64,
    allowance: f64,
    radius: f64,
}
impl<'a> Cut<'a> {
    pub(super) fn new(
        surface: &Surface,
        cylinder: &Cylinder,
        band: &'a Wall,
        policy: &'a BoundaryValidationPolicy,
    ) -> Option<Self> {
        let Surface::Plane(plane) = surface else {
            return None;
        };
        let section = plane_cylinder(
            plane,
            cylinder,
            &SectionPolicy {
                min_axis_dot: 1e-6,
                max_gap: policy.max_gap,
            },
        )
        .ok()?;
        let [lower, upper] = band.boundaries;
        let margins = [
            difference(section.axial(), lower),
            difference(upper, section.axial()),
        ];
        let axis = cylinder.frame().rows.map(|r| r[2]);
        let pf = plane.frame();
        let normal = exedra_math::cross(pf.rows.map(|r| r[0]), pf.rows.map(|r| r[1]));
        let slope = exedra_math::dot(normal, axis).abs() / exedra_math::norm(normal);
        // Convert support error to axial uncertainty before comparing to
        // the band. Near-parallel cuts amplify the same world-space gap.
        let scale = pf
            .rows
            .into_iter()
            .chain(cylinder.frame().rows)
            .map(|r| r[3].abs())
            .fold(cylinder.radius(), f64::max);
        let allowance = (band.max_gap + section.max_gap() + 256. * f64::EPSILON * scale) / slope;
        if !margins.iter().flatten().all(|x| x.is_finite()) {
            return None;
        }
        let clearance = policy.max_gap / slope + allowance;
        if !clearance.is_finite() {
            return None;
        }

        Some(Self {
            section,
            band,
            policy,
            margins,
            clearance,
            allowance,
            radius: cylinder.radius(),
        })
    }

    // A coincident rim without enough evidence must remain unresolved.
    pub(super) fn whole(&self, has_edge: impl Fn(EdgeId) -> bool) -> Option<Contact> {
        let Self {
            band,
            margins,
            clearance,
            allowance,
            ..
        } = *self;
        for (i, edge) in band.rim_edges.into_iter().enumerate() {
            if has_edge(edge) {
                let deviation = margins[i].into_iter().map(f64::abs).fold(0., f64::max);
                return Some(
                    if deviation + allowance <= self.policy.max_gap && margins[1 - i][0] > clearance
                    {
                        Contact::SharedRim(edge)
                    } else {
                        Contact::Unresolved
                    },
                );
            }
        }
        if margins.iter().any(|m| m[1] < -clearance) {
            return Some(Contact::Separated);
        }

        None
    }
    pub(super) fn clip<'s, F, E>(
        self,
        body: &Body<F, E>,
        plane: FaceId,
        region: &PlanarRegion,
        slot: usize,
        sweep: &'s mut Sweep,
    ) -> Option<CylindricalSection<'s>> {
        let face = &body.faces()[plane.index()];
        let TrimCurve::Harmonic {
            origin,
            cosine,
            sine,
            ..
        } = TrimCurve::from_conic(
            &face.surface,
            self.section.curve(),
            ParameterRange::new(0., TAU).ok()?,
        )?
        else {
            return None;
        };
        let path = self.section.axial().coefficients();
        let spans = super::turn::Turn {
            band: self.band,
            chart: core::array::from_fn(|i| [origin[i], cosine[i], sine[i]]),
            weight: [1., 0., 0.],
            rims: self.band.boundaries.map(|rim| {
                let b = rim.coefficients();
                core::array::from_fn(|j| path[j] - b[j])
            }),
            phase: self.section.phase(),
            sense: if self.section.reversed() { -1. } else { 1. },
            clearance: self.clearance,
            angular: self.clearance / self.radius + 1024. * f64::EPSILON,
            gap: self.policy.chart_separation.max(2. * self.clearance),
        }
        .clip(body, plane, region, slot, sweep)?;
        Some(CylindricalSection {
            support: self.section,
            spans,
        })
    }
}

impl<F, E> super::SectionContacts<'_, F, E> {
    /// Clip a transverse plane/cylinder ellipse to both certified faces.
    /// Supports full cylinder bands and rectangular sectors. Polygon rings
    /// can cut the ellipse. Elliptic rings must clear it. The output uses
    /// increasing ellipse angle whichever face comes first.
    ///
    /// Returns `Ok(None)` for unsupported surfaces, coincident rims, grazing
    /// roots, hits near polygon vertices and ambiguous event order. An
    /// empty slice is a complete miss. Uses the same work charge as
    /// [`Self::classify`] for plane/cylinder pairs.
    ///
    /// # Errors
    /// Rejects invalid or repeated faces and insufficient work before clipping.
    pub fn cylindrical_section(
        &mut self,
        pair: [FaceId; 2],
    ) -> Result<Option<CylindricalSection<'_>>, super::SectionContactError> {
        use super::{Region, SectionContactError as Error};
        let [a, b] = pair;
        if a == b || pair.iter().any(|id| id.index() >= self.regions.len()) {
            return Err(Error::InvalidPair(pair));
        }
        let input = match (&self.regions[a.index()], &self.regions[b.index()]) {
            (Region::Plane(p), Region::Cylinder(Some(band))) => Some((0, p, band)),
            (Region::Cylinder(Some(band)), Region::Plane(p)) => Some((1, p, band)),
            _ => None,
        };
        let cost = input.map_or(1, |(_, p, _)| 1 + p.edge_count);
        self.remaining = self.remaining.checked_sub(cost).ok_or(Error::WorkLimit)?;
        let Some((slot, p, band)) = input else {
            return Ok(None);
        };
        let plane = pair[slot];
        let Surface::Cylinder(c) = &self.body.faces()[pair[1 - slot].index()].surface else {
            unreachable!()
        };
        Ok(Cut::new(
            &self.body.faces()[plane.index()].surface,
            c,
            band,
            &self.policy,
        )
        .and_then(|cut| cut.clip(self.body, plane, p, slot, &mut self.sweep)))
    }
}
