// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::{Assembly, AssemblyError, PartDef, PartId, declared_slots};
use exedra_mesh::IndexedPolygons;

/// An assembly borrowing indexed polygon buffers for its parts.
///
/// Use [`Assembly::indexed`] to start one. The caller retains ownership of
/// points, counts, vertex indices and associated attributes. Face and corner
/// offsets remain in source order. No half-edge construction, rendering or
/// geometry fingerprinting occurs. Compilation requires a separate [`Assembly`]
/// with supported geometry sources.
///
/// ```
/// use exedra_assembly::Assembly;
/// use exedra_constructive::ir::Placement3;
/// use exedra_mesh::IndexedPolygons;
///
/// let points = [[0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]];
/// let corners = [0_i32, 1, 2, 0, 1, 3, 0, 3, 2, 1, 2, 3];
/// let polygons = IndexedPolygons::new(&points, &[3; 4], &corners)?;
/// let mut assembly = Assembly::indexed();
/// let part = assembly.add_indexed_part("cover", polygons, &[])?;
/// let mut mirror = Placement3::IDENTITY;
/// mirror.rows[0][0] = -1.;
/// assembly.add_placement_set(None, "pair", part, vec![Placement3::IDENTITY, mirror])?;
///
/// let local = assembly.inspect_winding(6);
/// assert_eq!(local[&part].as_ref().unwrap().flipped_faces, [0]);
/// assembly.visit_placements(|p| {
///     assert_eq!(p.part, part);
///     assert_eq!(p.world.reverses_orientation(), Some(p.placement == Some(1)));
/// });
/// # Ok::<(), Box<dyn std::error::Error>>(())
/// ```
pub type IndexedAssembly<'a, I = i32> = Assembly<IndexedPolygons<'a, I>>;

impl Assembly {
    /// Create an empty tree of borrowed indexed polygons. Choose signed or
    /// unsigned storage once per tree, usually inferred from the first part.
    #[must_use]
    pub fn indexed<'a, I: Copy + Into<i64>>() -> IndexedAssembly<'a, I> {
        Assembly::empty()
    }
}

impl<'a, I: Copy + Into<i64>> IndexedAssembly<'a, I> {
    /// Register one borrowed part for any number of instances or placement sets.
    /// The caller maps face assignments and corner attributes to source offsets.
    ///
    /// # Errors
    ///
    /// Rejects invalid or duplicate part keys and duplicate material slots.
    pub fn add_indexed_part(
        &mut self,
        key: &str,
        polygons: IndexedPolygons<'a, I>,
        slots: &[&str],
    ) -> Result<PartId, AssemblyError> {
        self.add_part_inner(key, || polygons, declared_slots(slots)?)
    }
}

impl<'a, I> PartDef<IndexedPolygons<'a, I>> {
    /// The borrowed buffers installed for this part, in their original order.
    #[must_use]
    pub fn polygons(&self) -> &IndexedPolygons<'a, I> {
        &self.source
    }
}

impl<I: Copy + Into<i64>> IndexedAssembly<'_, I> {
    /// Check each directly placed source as one closed shell, independently
    /// of placement reflections. Face and corner offsets address the borrowed
    /// source loops, including those with inconsistent winding. An unresolved
    /// part retains its own error without suppressing other results.
    ///
    /// See [`exedra_mesh_ops::measure::orient_indexed_shell`] for the pair budget
    /// and contact requirements. No source buffers are changed.
    #[must_use]
    pub fn inspect_winding(
        &self,
        max_pairs_per_part: usize,
    ) -> alloc::collections::BTreeMap<PartId, Result<crate::ShellOrientation, crate::ShellError>>
    {
        self.map_placed_parts(|part| {
            let p = part.polygons();
            exedra_mesh_ops::measure::orient_indexed_shell(
                p.positions(),
                p.faces(),
                max_pairs_per_part,
            )
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Occurrence, ShellError, SlotIndex};
    use alloc::{string::ToString, vec, vec::Vec};
    use exedra_constructive::ir::Placement3;
    use exedra_mesh::{
        BuildError, BuildParams, IndexedEdgeKind, Mesh, PartitionIndices, partition_faces,
    };

    #[test]
    fn rejected_sources_keep_their_indices_and_share_results_across_reflections() {
        let points = [
            [0., 0., 0.],
            [1., 0., 0.],
            [0., 1., 0.],
            [0., 0., 1.],
            [0., 0., -1.],
        ];
        let mixed = [0_i32, 1, 2, 0, 1, 3, 0, 3, 2, 1, 2, 3];
        let triple = [0_i32, 1, 2, 1, 0, 3, 0, 1, 4];
        for corners in [&mixed[..], &triple[..]] {
            let tris: Vec<_> = corners
                .as_chunks::<3>()
                .0
                .iter()
                .map(|row| row.map(|i| i as u32))
                .collect();
            assert!(matches!(
                Mesh::from_indexed_triangles(&points, &tris, &BuildParams::default()),
                Err(BuildError::NonManifoldEdge { .. })
            ));
        }
        let shell = IndexedPolygons::new(&points, &[3; 4], &mixed).unwrap();
        let sheet = IndexedPolygons::new(&points, &[3; 3], &triple).unwrap();
        let mut tree = Assembly::indexed();
        let part = tree.add_indexed_part("cover", shell, &["fabric"]).unwrap();
        let bad = tree.add_indexed_part("junction", sheet, &[]).unwrap();
        tree.add_indexed_part("unused", shell, &[]).unwrap();
        tree.set_part_material(part, "fabric", "blue").unwrap();
        let mut mirror = Placement3::IDENTITY;
        mirror.rows[0][0] = -1.;
        let frame = tree.add_frame(None, "frame", mirror).unwrap();
        tree.add_instance(Some(frame), "one", part, Placement3::IDENTITY)
            .unwrap();
        let pair = tree
            .add_placement_set(
                Some(frame),
                "pair",
                part,
                vec![mirror, Placement3::translate(2., 0., 0.)],
            )
            .unwrap();
        tree.bind_placement_material(pair, "fabric", "red").unwrap();
        tree.add_placement_set(None, "other", bad, vec![Placement3::IDENTITY])
            .unwrap();
        let local = tree.inspect_winding(6);
        assert_eq!(local.len(), 2);
        assert_eq!(local[&part].as_ref().unwrap().flipped_faces, [0]);
        assert!(matches!(
            local[&bad],
            Err(ShellError::Edge {
                kind: IndexedEdgeKind::NonManifold,
                ..
            })
        ));
        let mut calls = 0;
        let partitions = tree.map_placed_parts(|def| {
            calls += 1;
            let p = def.polygons();
            partition_faces(p.faces(), PartitionIndices::Original(p.positions().len())).unwrap()
        });
        assert_eq!(calls, 2);
        assert_eq!(partitions[&bad].components().next().unwrap(), &[0, 1, 2]);
        let mut seen = Vec::new();
        tree.visit_placements(|p| {
            let material = tree.resolved_level_material(p.occurrence, p.part, SlotIndex(0));
            seen.push((
                p.part,
                p.placement,
                p.world.reverses_orientation(),
                material,
            ));
            if p.occurrence == Occurrence::PlacementSet(pair) && p.placement == Some(1) {
                assert_eq!(p.world.transform_point([0.; 3]), [-2., 0., 0.]);
            }
        });
        assert_eq!(
            seen,
            [
                (bad, Some(0), Some(false), None),
                (part, Some(0), Some(false), Some("red")),
                (part, Some(1), Some(true), Some("red")),
                (part, None, Some(true), Some("blue")),
            ]
        );
        assert_eq!(
            tree.placement_set_path(pair).unwrap().to_string(),
            "frame/pair"
        );
        let mut copy = Assembly::indexed();
        let map = copy.append(None, &tree, "copy", mirror).unwrap();
        let p = copy.part(map.part(part).unwrap()).unwrap().polygons();
        assert!(core::ptr::eq(p.positions(), &points));
        assert!(core::ptr::eq(p.faces().next().unwrap(), &mixed[..3]));
    }
}
