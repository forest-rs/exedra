// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use alloc::collections::BTreeMap;
use exedra_constructive::ir::Placement3;
use exedra_mesh_ops::measure::{ShellError, ShellOrientation, orient_mesh_shell};

use crate::{
    ClearanceOccurrence, EvaluationSnapshot, PartId, RenderList, ResolvedRegion, SnapshotBody,
};

/// Local shell evidence shared by all placements of one part and body.
#[derive(Debug)]
#[non_exhaustive]
pub struct BodyWinding {
    /// Retained mesh and provenance. Use its face iteration order to resolve
    /// the offsets in [`Self::local`].
    pub body: SnapshotBody,
    /// Outward proposal in part coordinates, or why no outside was established.
    /// An open panel can be intentional. A refusal is never a recommendation
    /// to reverse the part or change its material.
    pub local: Result<ShellOrientation, ShellError>,
}

impl BodyWinding {
    /// Resolve the complete local reversal proposal to live retained faces.
    /// The IDs belong to this snapshot body, before triangle regrouping.
    ///
    /// # Errors
    ///
    /// Returns the local shell refusal unchanged if an outside is unknown.
    pub fn faces_to_reverse(
        &self,
    ) -> Result<impl ExactSizeIterator<Item = exedra_mesh::FaceId> + '_, ShellError> {
        let offsets = &self.local.as_ref().map_err(|e| *e)?.flipped_faces;
        let mut faces = self.body.geometry().mesh.faces().enumerate();
        Ok(offsets.iter().map(move |&target| {
            faces
                .find(|(i, _)| *i == target)
                .expect("shell offsets follow live face order")
                .1
        }))
    }
}

/// Winding of one placed body. The placement and geometry have separate signs.
#[derive(Debug)]
#[non_exhaustive]
pub struct PlacedWinding<'a> {
    /// The same instance path and optional set index used for clearance.
    pub occurrence: ClearanceOccurrence<'a>,
    /// Source geometry and its local orientation assessment.
    pub source: &'a BodyWinding,
    /// Local-to-world placement captured by the snapshot.
    pub world: &'a Placement3,
    /// Whether the composed world placement reverses winding. Singular or
    /// nonfinite placements give `None`, even for an outward local shell.
    /// Account for this once when baking a transform into geometry. A renderer
    /// that already handles reflections needs no change to the indices.
    pub reflected: Option<bool>,
    /// Compiled ranges and resolved material keys for this occurrence.
    pub regions: &'a [ResolvedRegion],
}

/// Read-only assessment of the base-level bodies placed in a snapshot.
/// Stores one result per used part and body, independent of placement count.
#[derive(Debug)]
pub struct WindingSurvey<'a> {
    render: &'a RenderList,
    bodies: BTreeMap<(PartId, u32), BodyWinding>,
}

impl EvaluationSnapshot {
    /// Assess each placed body as a single closed shell in its local frame.
    ///
    /// Inspects retained topology before normal, material and texture splits.
    /// `max_pairs_per_body` applies independently to each distinct part and
    /// body. A refusal on one body leaves other assessments available.
    /// This measures tessellated geometry. It does not evaluate unplaced
    /// definitions, infer cavity roles or inspect contact between bodies.
    ///
    /// Iterate [`WindingSurvey::bodies`] to review potential source edits once.
    /// Use [`WindingSurvey::placements`] to inspect nested reflections and
    /// resolved finishes without changing shared geometry.
    #[must_use]
    pub fn inspect_winding(&self, max_pairs_per_body: usize) -> WindingSurvey<'_> {
        let render = self.render();
        let mut bodies = BTreeMap::new();
        let items = render.items.iter().map(|i| (i.part, i.body));
        let batches = render
            .batches
            .iter()
            .filter(|b| !b.is_empty())
            .map(|b| (b.part, b.body));
        for key in items.chain(batches) {
            bodies.entry(key).or_insert_with(|| {
                let body = self
                    .body(key.0, key.1)
                    .expect("render list and geometry share a snapshot");
                let local = orient_mesh_shell(&body.geometry().mesh, max_pairs_per_body);
                BodyWinding { body, local }
            });
        }
        WindingSurvey { render, bodies }
    }
}

impl WindingSurvey<'_> {
    /// Visit local results in part order, then body order.
    pub fn bodies(&self) -> impl ExactSizeIterator<Item = &BodyWinding> {
        self.bodies.values()
    }

    /// Visit individual drawables, then batch placements in render-list order.
    /// Computes the world sign on demand without allocating a placement list.
    pub fn placements(&self) -> impl Iterator<Item = PlacedWinding<'_>> {
        let items = self.render.items.iter().map(|item| PlacedWinding {
            occurrence: ClearanceOccurrence {
                path: &item.path,
                placement: None,
            },
            source: &self.bodies[&(item.part, item.body)],
            world: &item.world,
            reflected: item.world.reverses_orientation(),
            regions: &item.regions,
        });
        let batches = self
            .render
            .batches
            .iter()
            .filter(|b| !b.is_empty())
            .flat_map(|batch| {
                let source = &self.bodies[&(batch.part, batch.body)];
                batch
                    .world
                    .iter()
                    .enumerate()
                    .map(move |(i, world)| PlacedWinding {
                        occurrence: ClearanceOccurrence {
                            path: &batch.path,
                            placement: Some(crate::len_u32(i)),
                        },
                        source,
                        world,
                        reflected: world.reverses_orientation(),
                        regions: &batch.regions,
                    })
            });
        items.chain(batches)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Assembly, CompilePolicy, PartCompiler};
    use alloc::vec;
    use exedra_mesh::{IndexedEdgeKind, Mesh};
    use exedra_mesh_ops::measure::{PolygonSurfaceError, SurfaceDistanceError};

    #[test]
    fn one_source_assessment_survives_mixed_placements_and_independent_refusals() {
        let p = [[0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]];
        let inside =
            Mesh::from_polygons(&p, &[&[0, 1, 2], &[0, 3, 1], &[0, 2, 3], &[1, 3, 2]]).unwrap();
        let panel = Mesh::from_polygons(&p[..3], &[&[0, 1, 2]]).unwrap();
        let mut a = Assembly::new();
        let part = a.add_baked_part("inward", inside, &[]).unwrap();
        let fabric = a.add_baked_part("fabric", panel.clone(), &[]).unwrap();
        a.add_baked_part("unused", panel, &[]).unwrap();
        let mut mirror = Placement3::IDENTITY;
        mirror.rows[0][0] = -1.;
        let mut flat = mirror;
        flat.rows[1][1] = 0.;
        let group = a.add_frame(None, "group", mirror).unwrap();
        a.add_instance(Some(group), "loose", part, Placement3::IDENTITY)
            .unwrap();
        a.add_instance(None, "panel", fabric, Placement3::IDENTITY)
            .unwrap();
        a.add_placement_set(Some(group), "copies", part, vec![mirror, flat])
            .unwrap();
        let snapshot = PartCompiler::new()
            .compile_snapshot(&a, &CompilePolicy::default())
            .unwrap();
        let short = snapshot.inspect_winding(0);
        assert!(matches!(
            short.bodies().next().unwrap().local,
            Err(ShellError::Surface(PolygonSurfaceError::Surface {
                cause: SurfaceDistanceError::SearchLimit { examined: 0 },
                ..
            }))
        ));
        let survey = snapshot.inspect_winding(6);
        assert_eq!(survey.bodies().len(), 2);
        let mut placements = survey.placements();
        let loose = placements.next().unwrap();
        assert_eq!(loose.reflected, Some(true));
        assert!(
            loose
                .source
                .faces_to_reverse()
                .unwrap()
                .eq(loose.source.body.geometry().mesh.faces())
        );
        assert_eq!(loose.source.local.as_ref().unwrap().flipped_faces.len(), 4);
        let sheet = placements.next().unwrap();
        assert!(matches!(
            sheet.source.faces_to_reverse(),
            Err(ShellError::Edge {
                kind: IndexedEdgeKind::Boundary,
                ..
            })
        ));
        let double = placements.next().unwrap();
        assert_eq!(double.occurrence.placement, Some(0));
        assert_eq!(double.reflected, Some(false));
        assert!(core::ptr::eq(loose.source, double.source));
        let collapsed = placements.next().unwrap();
        assert_eq!(collapsed.reflected, None);
        assert!(core::ptr::eq(loose.source, collapsed.source));
        assert!(placements.next().is_none());
    }
}
