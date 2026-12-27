// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::{
    BoundaryValidationError, BoundaryValidationPolicy, TrimValidation, trims::PlanarRegion,
};
use crate::{
    body::{Body, CylindricalBand, EdgeId, FaceId, ValidationPolicy},
    geometry::{
        Surface,
        intersection::{AxialHarmonic, SectionPolicy, plane_cylinder},
    },
};
use alloc::{boxed::Box, vec::Vec};

/// Whole-section evidence on a pair of bounded native faces.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SectionContact {
    /// The section misses at least one trimmed region.
    Separated,
    /// The whole section agrees with this common topological rim within policy.
    SharedRim(EdgeId),
    /// A complete section runs through both face interiors.
    Crossing,
    /// Unsupported geometry, a partially clipped section or insufficient clearance.
    /// This never establishes separation.
    Unresolved,
}

/// Why a section query could not run.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SectionContactError {
    /// The pair repeats a face or refers outside the prepared body.
    InvalidPair([FaceId; 2]),
    /// Insufficient remaining work to test this pair.
    WorkLimit,
}
impl core::fmt::Display for SectionContactError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::InvalidPair(pair) => write!(f, "invalid section pair {pair:?}"),
            Self::WorkLimit => f.write_str("section contact budget exhausted"),
        }
    }
}
impl core::error::Error for SectionContactError {}

#[derive(Debug)]
enum Region {
    Plane(PlanarRegion),
    Band(Box<CylindricalBand>),
    Other,
}

/// Repeated whole-section checks on a locally validated body.
///
/// Supports transverse cuts of full-turn cylinder bands by planes with
/// polygonal or complete elliptic rings. The axial comparison covers the
/// entire section. A shared rim also requires the same native edge ID.
/// The caller can use [`crate::bounds::FaceIndex`] for candidate generation.
/// These checks give model-gap evidence, not exact polygon predicates or
/// a solid validity certificate.
#[derive(Debug)]
pub struct SectionContacts<'a, F = (), E = ()> {
    body: &'a Body<F, E>,
    regions: Vec<Region>,
    policy: BoundaryValidationPolicy,
    remaining: usize,
}

impl<'a, F, E> SectionContacts<'a, F, E> {
    /// Validate local arrangements and prepare the supported trim regions once.
    /// The query budget is independent of local validation work.
    ///
    /// # Errors
    /// Returns the local validation error if the boundary cannot be admitted.
    /// A face lacking a trim proof stays unresolved.
    pub fn prepare(
        body: &'a Body<F, E>,
        policy: &BoundaryValidationPolicy,
        max_tests: usize,
    ) -> Result<Self, BoundaryValidationError> {
        let boundary =
            body.indexed_boundary(policy, &mut crate::geometry::SourceBudget::default())?;
        let regions = body
            .faces()
            .iter()
            .enumerate()
            .map(|(i, f)| {
                if !matches!(boundary.report.face_trims[i], TrimValidation::Certified(_)) {
                    return Region::Other;
                }
                let id = FaceId(crate::usize_to_u32(i));
                match &f.surface {
                    Surface::Plane(_) => {
                        PlanarRegion::prepare(body, id, &boundary.trims).map(Region::Plane)
                    }
                    Surface::Cylinder(_) => body
                        .cylindrical_band(
                            id,
                            &ValidationPolicy {
                                max_gap: policy.max_gap,
                            },
                        )
                        .ok()
                        .map(|b| Region::Band(Box::new(b))),
                    _ => None,
                }
                .unwrap_or(Region::Other)
            })
            .collect();
        Ok(Self {
            body,
            regions,
            policy: *policy,
            remaining: max_tests,
        })
    }

    /// Unspent work units.
    #[must_use]
    pub fn remaining(&self) -> usize {
        self.remaining
    }

    /// Check two distinct faces in either order. Charge one unit per pair
    /// and one per planar edge for a supported plane and band.
    ///
    /// # Errors
    /// Invalid IDs and insufficient work are refused before testing the pair.
    pub fn classify(&mut self, pair: [FaceId; 2]) -> Result<SectionContact, SectionContactError> {
        use SectionContactError as Error;
        let [a, b] = pair;
        if a == b || pair.iter().any(|i| i.index() >= self.regions.len()) {
            return Err(Error::InvalidPair(pair));
        }
        let prepared = match (&self.regions[a.index()], &self.regions[b.index()]) {
            (Region::Plane(p), Region::Band(c)) => Some((a, b, p, c)),
            (Region::Band(c), Region::Plane(p)) => Some((b, a, p, c)),
            _ => None,
        };
        let cost = prepared.map_or(1, |(_, _, p, _)| p.edges.len() + 1);
        self.remaining = self.remaining.checked_sub(cost).ok_or(Error::WorkLimit)?;
        let Some((a, b, region, band)) = prepared else {
            return Ok(SectionContact::Unresolved);
        };
        let plane = &self.body.faces()[a.index()].surface;
        let Surface::Cylinder(cylinder) = &self.body.faces()[b.index()].surface else {
            unreachable!()
        };
        Ok(cut(plane, region, cylinder, band, &self.policy).unwrap_or(SectionContact::Unresolved))
    }
}

// Outward range of a difference over the full period. Subtract the
// coefficients before bounding, so common oblique slopes cancel.
fn difference(a: AxialHarmonic, b: AxialHarmonic) -> [f64; 2] {
    let [z, x, y] = a.coefficients();
    let [z0, x0, y0] = b.coefficients();
    let r = ((x - x0).abs().next_up() + (y - y0).abs().next_up()).next_up();
    [
        ((z - z0).next_down() - r).next_down(),
        ((z - z0).next_up() + r).next_up(),
    ]
}

fn cut(
    surface: &Surface,
    region: &PlanarRegion,
    cylinder: &crate::geometry::Cylinder,
    band: &CylindricalBand,
    policy: &BoundaryValidationPolicy,
) -> Option<SectionContact> {
    use SectionContact as Contact;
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
    let [lower, upper] = band.boundaries();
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
    let allowance = (band.max_gap() + section.max_gap() + 256. * f64::EPSILON * scale) / slope;
    if !margins.iter().flatten().all(|x| x.is_finite()) {
        return None;
    }
    let clearance = policy.max_gap / slope + allowance;
    if !clearance.is_finite() {
        return None;
    }
    for (i, edge) in band.rim_edges().into_iter().enumerate() {
        if region.edges.contains(&edge) {
            let deviation = margins[i].into_iter().map(f64::abs).fold(0., f64::max);
            return (deviation + allowance <= policy.max_gap && margins[1 - i][0] > clearance)
                .then_some(Contact::SharedRim(edge));
        }
    }
    if margins.iter().any(|m| m[1] < -clearance) {
        return Some(Contact::Separated);
    }
    if !margins.iter().all(|m| m[0] > clearance) {
        return None;
    }
    let gap = policy.chart_separation.max(2. * clearance);
    let inside = region.contains_section(surface, section.curve(), gap)?;
    Some(if inside {
        Contact::Crossing
    } else {
        Contact::Separated
    })
}
