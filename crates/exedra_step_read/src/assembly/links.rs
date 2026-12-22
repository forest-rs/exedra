// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Geometry attached to an assembly frame through an untransformed link.

use crate::{DataProblem as Problem, Document, Entity, data::Result};
use alloc::collections::BTreeMap;

const LINK: &str = "SHAPE_REPRESENTATION_RELATIONSHIP";
const FRAME: &str = "SHAPE_REPRESENTATION";
const BREP: &str = "ADVANCED_BREP_SHAPE_REPRESENTATION";

/// One-hop geometry associations for a single document. Build once with
/// [`Document::shape_links`] and reuse across occurrences.
#[derive(Debug)]
pub struct ShapeLinks<'a> {
    doc: &'a Document<'a>,
    linked: BTreeMap<u64, Result<Entity<'a>>>,
}

impl Document<'_> {
    /// Index simple, untransformed links from placement frames to advanced
    /// B-reps. Either endpoint order is accepted. Assembly transformations
    /// are handled separately by [`super::ProductGraph::placements`].
    ///
    /// # Errors
    /// Reports malformed relationships or unresolved endpoints. Ambiguous
    /// choices and incompatible contexts are local to [`ShapeLinks::geometry`].
    pub fn shape_links(&self) -> Result<ShapeLinks<'_>> {
        let mut linked = BTreeMap::new();
        for link in self.entities() {
            if link.components().len() != 1 || link.find(LINK)?.is_none() {
                continue;
            }
            let a = link.follow(LINK, 2)?;
            let b = link.follow(LINK, 3)?;
            let (frame, brep) = if a.find(FRAME)?.is_some() && b.find(BREP)?.is_some() {
                (a, b)
            } else if b.find(FRAME)?.is_some() && a.find(BREP)?.is_some() {
                (b, a)
            } else {
                continue;
            };
            let check = || {
                if frame.follow(FRAME, 2)?.number() != brep.follow(BREP, 2)?.number() {
                    return Err(link.problem(Problem::Relationship));
                }
                for item in frame.shape_items()? {
                    if item?.find("AXIS2_PLACEMENT_3D")?.is_none() {
                        return Err(frame.problem(Problem::Ambiguous("direct and linked geometry")));
                    }
                }
                Ok(brep)
            };
            linked
                .entry(frame.number())
                .and_modify(|entry: &mut Result<Entity<'_>>| {
                    if let Ok(previous) = entry
                        && previous.number() != brep.number()
                    {
                        *entry = Err(frame.problem(Problem::Ambiguous(BREP)));
                    }
                })
                .or_insert_with(check);
        }
        Ok(ShapeLinks { doc: self, linked })
    }
}

impl<'a> ShapeLinks<'a> {
    /// Resolve a placed representation to the entity whose items provide
    /// geometry. Direct representations and unlinked parents pass through.
    /// Continue to use the original frame for placement and provenance.
    ///
    /// # Errors
    /// Rejects a representation from another document, competing geometry,
    /// or a link across representation contexts.
    pub fn geometry(&self, representation: Entity<'a>) -> Result<Entity<'a>> {
        if !core::ptr::eq(self.doc, representation.doc) {
            return Err(representation.problem(Problem::Relationship));
        }
        self.linked
            .get(&representation.number())
            .copied()
            .unwrap_or(Ok(representation))
    }
}
