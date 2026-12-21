// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::{Assembly, InstanceId, Occurrence, PartDef, PartId};
use alloc::{collections::BTreeMap, vec::Vec};
use exedra_constructive::ir::Placement3;

/// One base-level placement before compilation or body expansion.
#[derive(Debug, Clone, Copy)]
#[non_exhaustive]
pub struct PlacedPart {
    /// Part definition shared by all occurrences of this part.
    pub part: PartId,
    /// Instance or set that owns material bindings and metadata.
    pub occurrence: Occurrence,
    /// Zero-based index within a placement set, or `None` for an instance.
    pub placement: Option<u32>,
    /// Composed transform from part space to assembly space.
    pub world: Placement3,
}

impl<S> Assembly<S> {
    /// Compute a local result once per directly placed part, in order of
    /// first use among registered instances followed by placement sets.
    /// Skips unplaced definitions and alternate levels of detail. Placement
    /// sets contribute one reference regardless of their length.
    pub fn map_placed_parts<'a, T>(
        &'a self,
        mut f: impl FnMut(&'a PartDef<S>) -> T,
    ) -> BTreeMap<PartId, T> {
        let mut results = BTreeMap::new();
        let parts = self.instances.iter().filter_map(|i| i.part());
        let sets = self.placement_sets.iter().map(|s| s.part());
        for part in parts.chain(sets) {
            results
                .entry(part)
                .or_insert_with(|| f(&self.parts[part.0 as usize]));
        }
        results
    }

    /// Visit each base-level placement in world space without compiling geometry.
    ///
    /// Visits root placement sets first, then instances in depth-first order,
    /// each followed by its own sets before its children. Frames contribute
    /// their transforms only. Set elements arrive in index order without an
    /// expanded list. Traversal storage grows with branching depth.
    /// Use [`Self::resolved_level_material`] with the occurrence
    /// and part to resolve a slot, or [`Self::map_placed_parts`] to look up
    /// local measurements by part.
    pub fn visit_placements(&self, mut visit: impl FnMut(PlacedPart)) {
        self.walk_occurrences(|occurrence, world| match occurrence {
            Occurrence::Instance(id) => visit(PlacedPart {
                part: self.instances[id.0 as usize]
                    .part()
                    .expect("placed instance"),
                occurrence,
                placement: None,
                world,
            }),
            Occurrence::PlacementSet(id) => {
                let set = &self.placement_sets[id.0 as usize];
                for (i, local) in set.placements().iter().enumerate() {
                    visit(PlacedPart {
                        part: set.part(),
                        occurrence,
                        placement: Some(crate::len_u32(i)),
                        world: world * *local,
                    });
                }
            }
        });
    }

    // A set receives its parent transform so render extraction can keep it batched.
    pub(crate) fn walk_occurrences(&self, mut visit: impl FnMut(Occurrence, Placement3)) {
        for &set in self.root_placement_sets() {
            visit(Occurrence::PlacementSet(set), Placement3::IDENTITY);
        }
        // Save only unfinished sibling ranges when descending a branch.
        // Flat trees and single-child chains need no traversal allocation.
        let mut pending: Vec<(&[InstanceId], Option<Placement3>)> = Vec::new();
        let mut siblings = self.roots();
        let mut parent: Option<Placement3> = None;
        loop {
            let Some((&id, rest)) = siblings.split_first() else {
                let Some(resume) = pending.pop() else { break };
                (siblings, parent) = resume;
                continue;
            };
            siblings = rest;
            let inst = &self.instances[id.0 as usize];
            let local = *inst.placement();
            let world = parent.map_or(local, |p| p * local);
            if inst.part().is_some() {
                visit(Occurrence::Instance(id), world);
            }
            for &set in inst.placement_sets() {
                visit(Occurrence::PlacementSet(set), world);
            }
            if !inst.children().is_empty() {
                if !rest.is_empty() {
                    pending.push((rest, parent));
                }
                siblings = inst.children();
                parent = Some(world);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use exedra_mesh::IndexedPolygons;

    #[test]
    fn resumes_each_sibling_range_with_its_own_parent_transform() {
        let mut tree = Assembly::indexed();
        let polygons = IndexedPolygons::new(&[[0.; 3]; 3], &[3_u32], &[0, 1, 2]).unwrap();
        let part = tree.add_indexed_part("part", polygons, &[]).unwrap();
        let shift = |x| Placement3::translate(x, 0., 0.);
        let root = tree.add_frame(None, "root", shift(10.)).unwrap();
        let child = tree
            .add_instance(Some(root), "first", part, shift(2.))
            .unwrap();
        tree.add_instance(Some(child), "leaf", part, shift(1.))
            .unwrap();
        tree.add_instance(Some(root), "second", part, shift(5.))
            .unwrap();
        tree.add_instance(None, "last", part, shift(9.)).unwrap();
        let mut positions = Vec::new();
        tree.visit_placements(|p| positions.push(p.world.transform_point([0.; 3])[0]));
        assert_eq!(positions, [12., 13., 15., 9.]);
    }
}
