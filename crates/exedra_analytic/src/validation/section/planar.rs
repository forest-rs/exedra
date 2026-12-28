// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::{Region, SectionContact, SectionContactError, SectionContacts};
use crate::{
    body::FaceId,
    query::section::{PlanarSection, clip},
};

pub(super) fn contact(section: &PlanarSection<'_>) -> SectionContact {
    if section.spans.is_empty() {
        return SectionContact::Separated;
    }
    if section
        .spans
        .iter()
        .any(|s| s.edges == [None; 2] && s.ends[0].parameter < s.ends[1].parameter)
    {
        return SectionContact::Crossing;
    }
    if let [span] = section.spans
        && let [Some(a), Some(b)] = span.edges
        && a == b
    {
        return SectionContact::SharedEdge(a);
    }
    SectionContact::Unresolved
}

impl<F, E> SectionContacts<'_, F, E> {
    /// Intersect two certified planar faces along their common line.
    /// Supports straight and elliptic boundaries, including holes and
    /// collinear edges. A full clamped spline can be excluded by its hull,
    /// meet the line at one end, or cross once with strictly ordered
    /// control heights. A result can include several disjoint intervals.
    /// No topology is changed. Scratch grows to the largest query so far.
    ///
    /// Returns `Ok(None)` for unsupported geometry, nearly parallel planes,
    /// grazing conics or ambiguous event order. This is distinct from
    /// `Some` with an empty slice. Positions are floating-point model-gap
    /// evidence, not exact predicates. The budget pays one unit per pair
    /// plus one per boundary use and spline control on both eligible faces.
    ///
    /// # Errors
    /// Rejects repeated or unknown faces and insufficient work before clipping.
    pub fn planar_section(
        &mut self,
        pair: [FaceId; 2],
    ) -> Result<Option<PlanarSection<'_>>, SectionContactError> {
        let [a, b] = pair;
        if a == b || pair.iter().any(|i| i.index() >= self.regions.len()) {
            return Err(SectionContactError::InvalidPair(pair));
        }
        let planar = match (&self.regions[a.index()], &self.regions[b.index()]) {
            (Region::Plane(x), Region::Plane(y)) => {
                Some(x.section_work.saturating_add(y.section_work))
            }
            _ => None,
        };
        self.remaining = self
            .remaining
            .checked_sub(planar.unwrap_or(0).saturating_add(1))
            .ok_or(SectionContactError::WorkLimit)?;
        if planar.is_none() {
            return Ok(None);
        }
        Ok(clip(
            self.body,
            &self.trims,
            &mut self.sweep,
            pair,
            self.policy.max_gap,
        ))
    }
}
