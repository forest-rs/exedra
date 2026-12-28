// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Clip a transverse ellipse in its own angle. The wall's native azimuth
//! may run backwards and its sector can straddle the ellipse seam.

use super::{BoundaryValidationPolicy, PlanarRegion, SectionContact as Contact, Wall, difference};
use crate::{
    body::{Body, EdgeId, FaceId, TrimCurve},
    geometry::{
        Cylinder, ParameterRange, Surface,
        intersection::{PlaneCylinderSection, SectionPolicy, axis, plane_cylinder},
    },
    query::section::{CylindricalSection, Sweep},
    validation::trims::{Shape, separated},
};
use core::f64::consts::TAU;
use exedra_math::predicates::{MAX_COORDINATE, Orientation, orient2d};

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
        let gap = self.policy.chart_separation.max(2. * self.clearance);
        if !gap.is_finite() {
            return None;
        }
        sweep.begin_turn();
        self.wall_events(1 - slot, sweep)?;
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
        let ellipse = Shape::Ellipse {
            center: origin,
            cosine,
            sine,
            reversed: false,
        };
        // The harmonic comparison uses model lengths in the plane's
        // near-rigid chart. Include roundoff at the scale of the operands,
        // even if the resulting intersection is close to the origin.
        let scale = origin
            .into_iter()
            .chain(cosine)
            .chain(sine)
            .chain(face.domain.u.bounds())
            .chain(face.domain.v.bounds())
            .map(f64::abs)
            .fold(1., f64::max);
        let gap = gap + 1024. * f64::EPSILON * scale;
        let rings = region.rings.as_ref()?;
        for (ring, l) in rings.iter().zip(&face.loops) {
            if separated(ring, &ellipse, gap) {
                continue;
            }
            let Shape::Polygon(points) = ring else {
                return None;
            };
            let uses = &body.loops()[l.index()].coedges;
            for (i, co) in uses.iter().enumerate() {
                let a = points[i];
                let b = points[(i + 1) % points.len()];
                let d = [b[0] - a[0], b[1] - a[1]];
                let len = libm::hypot(d[0], d[1]);
                if len <= gap || !len.is_finite() {
                    return None;
                }
                let [x, y] = d.map(|v| v / len);
                let project = |[u, v]: [f64; 2]| [x * u + y * v, x * v - y * u];
                let [p, h] = project([origin[0] - a[0], origin[1] - a[1]]);
                let [q, k] = project(cosine);
                let [r, m] = project(sine);
                axis::harmonic([h, k, m], gap, |t, error| {
                    let (s, c) = libm::sincos(t);
                    let along = p + q * c + r * s;
                    let margin = gap + libm::hypot(q, r) * (error + 1024. * f64::EPSILON);
                    if !along.is_finite() || !margin.is_finite() {
                        return None;
                    }
                    if along < -margin || along > len + margin {
                        return Some(());
                    }
                    if along <= margin || along >= len - margin {
                        return None;
                    }
                    sweep.crossing(slot, co.edge, t, error)
                })?;
            }
        }
        let spans = sweep.periodic(|t| {
            let (s, c) = libm::sincos(t);
            let point = core::array::from_fn(|i| origin[i] + cosine[i] * c + sine[i] * s);
            let mut planar = true;
            for (i, ring) in rings.iter().enumerate() {
                let inside = match ring {
                    Shape::Polygon(points) => inside_polygon(points, point)?,
                    _ => ring.contains(point)?,
                };
                if inside != (i == 0) {
                    planar = false;
                    break;
                }
            }
            let mut inside = [false; 2];
            inside[slot] = planar;
            inside[1 - slot] = self.on_wall(t)?;
            Some(inside)
        })?;
        Some(CylindricalSection {
            support: self.section,
            spans,
        })
    }

    fn on_wall(&self, t: f64) -> Option<bool> {
        let u = self.section.cylinder_angle(t)?;
        if let Some([(lo, _), (hi, _)]) = self.band.sides
            && unwrap(u, lo) >= hi
        {
            return Some(false);
        }
        let [a, b] = self.band.boundaries;
        let v = self.section.axial().at(u)?;
        Some(a.at(u)? < v && v < b.at(u)?)
    }

    fn wall_events(&self, slot: usize, sweep: &mut Sweep) -> Option<()> {
        let angle = |u: f64| {
            let t = u - self.section.phase();
            if self.section.reversed() { -t } else { t }
        };
        let du = self.clearance / self.radius + 1024. * f64::EPSILON;
        let path = self.section.axial();
        if let Some(sides) = self.band.sides {
            let [(lo, _), (hi, _)] = sides;
            if lo.abs().max(hi.abs()) > 32. || (hi - lo).min(TAU - (hi - lo)) <= 2. * du {
                return None;
            }
            for (u, id) in sides {
                let [a, b] = self.band.boundaries;
                let h = path.at(u)?;
                let d = [h - a.at(u)?, b.at(u)? - h];
                if d.iter().any(|v| v.abs() <= self.clearance) {
                    return None;
                }
                if d.iter().all(|v| *v > self.clearance) {
                    sweep.crossing(slot, id, angle(u), du)?;
                }
            }
        }
        for (i, rim) in self.band.boundaries.iter().enumerate() {
            let a = path.coefficients();
            let b = rim.coefficients();
            axis::harmonic(
                core::array::from_fn(|j| a[j] - b[j]),
                self.clearance,
                |u, error| {
                    if let Some([(lo, _), (hi, _)]) = self.band.sides {
                        let t = unwrap(u, lo);
                        if (t - lo).min((t - hi).abs()).min(lo + TAU - t) <= du + error {
                            return None;
                        }
                        if t > hi {
                            return Some(());
                        }
                    }
                    sweep.crossing(slot, self.band.rim_edges[i], angle(u), error)
                },
            )?;
        }
        Some(())
    }
}

fn unwrap(u: f64, lo: f64) -> f64 {
    u + TAU * libm::ceil((lo - u) / TAU)
}

// The seed is separated from all boundary events. A half-open ray
// counts each vertex once without constructing a second polygon.
fn inside_polygon(points: &[[f64; 2]], p: [f64; 2]) -> Option<bool> {
    if !points
        .iter()
        .flatten()
        .chain(&p)
        .all(|x| x.abs() <= MAX_COORDINATE)
    {
        return None;
    }
    let mut inside = false;
    for (&a, &b) in points.iter().zip(points.iter().cycle().skip(1)) {
        if (a[1] > p[1]) != (b[1] > p[1]) {
            let side = orient2d(a, b, p);
            if side == Orientation::Collinear {
                return None;
            }
            inside ^= (side == Orientation::Ccw) == (a[1] < b[1]);
        }
    }
    Some(inside)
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
