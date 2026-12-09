// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use std::collections::{HashMap, HashSet};

use exedra_mesh::TriMesh;
use meshopt::VertexDataAdapter;

use super::{LodError, LodOptions};

type Edge = [u32; 2];

fn edges(t: &[u32; 3]) -> [Edge; 3] {
    [[t[0], t[1]], [t[1], t[2]], [t[2], t[0]]].map(|[a, b]| [a.min(b), a.max(b)])
}

fn position_key(position: [f32; 3]) -> [u32; 3] {
    position.map(|v| if v == 0.0 { 0 } else { v.to_bits() })
}

pub(super) struct WorkingMesh {
    indices: Vec<u32>,
    // A render vertex can serve two materials even when its authored streams agree.
    vertices: Vec<(u32, u32)>,
    locks: Vec<bool>,
    protected_edges: HashSet<Edge>,
    regions: HashSet<u32>,
}

impl WorkingMesh {
    pub(super) fn new(mesh: &TriMesh, options: &LodOptions<'_>) -> Self {
        let mut indices = Vec::with_capacity(mesh.indices.len());
        let mut vertices = Vec::new();
        let mut lookup = HashMap::new();
        let mut regions = HashSet::new();
        for (face, triangle) in mesh.indices.as_chunks::<3>().0.iter().enumerate() {
            let region = options.triangle_regions.map_or(0, |r| r[face]);
            if options.triangle_regions.is_some() {
                regions.insert(region);
            }
            for &v in triangle {
                let index = lookup.entry((v, region)).or_insert_with(|| {
                    let index =
                        u32::try_from(vertices.len()).expect("at most one vertex per index");
                    vertices.push((v, region));
                    index
                });
                indices.push(*index);
            }
        }
        // Classify positions as a group so a lock on one side of a seam protects both.
        struct PositionGroup {
            first: (u32, u32),
            shared_region: bool,
            locked: bool,
        }
        let keys: Vec<_> = vertices
            .iter()
            .map(|&(v, _)| position_key(mesh.positions[v as usize]))
            .collect();
        let mut groups = HashMap::new();
        for (&key, &(v, region)) in keys.iter().zip(&vertices) {
            let group = groups.entry(key).or_insert(PositionGroup {
                first: (v, region),
                shared_region: false,
                locked: false,
            });
            group.shared_region |= group.first.1 != region;
            group.locked |= group.shared_region || (options.lock_boundaries && group.first.0 != v);
        }
        for &v in options.locked_vertices {
            let key = position_key(mesh.positions[v as usize]);
            groups.get_mut(&key).expect("validated lock").locked = true;
        }
        let mut protected_edges = HashSet::new();
        if options.lock_boundaries || regions.len() > 1 {
            let mut incidence = HashMap::new();
            for edge in indices.as_chunks::<3>().0.iter().flat_map(edges) {
                let both = edge.map(|v| keys[v as usize]);
                if options.lock_boundaries || both.iter().all(|k| groups[k].shared_region) {
                    // Only one incident triangle makes an edge a border in this render chart.
                    incidence
                        .entry(edge)
                        .and_modify(|once| *once = false)
                        .or_insert(true);
                }
            }
            for (edge, once) in incidence {
                if once {
                    protected_edges.insert(edge);
                    for v in edge {
                        groups
                            .get_mut(&keys[v as usize])
                            .expect("existing position")
                            .locked = true;
                    }
                }
            }
        }
        let locks = keys.iter().map(|key| groups[key].locked).collect();
        Self {
            indices,
            vertices,
            locks,
            protected_edges,
            regions,
        }
    }

    pub(super) fn source(&self, vertex: u32) -> u32 {
        self.vertices[vertex as usize].0
    }
    pub(super) fn region(&self, vertex: u32) -> u32 {
        self.vertices[vertex as usize].1
    }

    pub(super) fn reduce(
        &self,
        mesh: &TriMesh,
        options: &LodOptions<'_>,
    ) -> Result<(Vec<u32>, f32), LodError> {
        let mut error = 0.0;
        let positions: Vec<_> = self
            .vertices
            .iter()
            .map(|&(v, _)| mesh.positions[v as usize])
            .collect();
        let adapter = VertexDataAdapter::new(
            meshopt::typed_to_bytes(&positions),
            size_of::<[f32; 3]>(),
            0,
        )
        .expect("packed f32 positions");
        let extent = meshopt::simplify_scale(&adapter);
        if !extent.is_finite() || !extent.recip().is_finite() {
            return Err(LodError::NumericRange);
        }
        let count = options.target_triangles * 3; // Only called for targets smaller than the input.
        let flags = meshopt::SimplifyOptions::None;
        let indices = if mesh.normals.is_empty() && mesh.uvs.is_empty() {
            meshopt::simplify_with_locks(
                &self.indices,
                &adapter,
                &self.locks,
                count,
                options.max_error,
                flags,
                Some(&mut error),
            )
        } else {
            let components =
                3 * usize::from(!mesh.normals.is_empty()) + 2 * usize::from(!mesh.uvs.is_empty());
            let mut values = Vec::with_capacity(self.vertices.len() * components);
            for &(v, _) in &self.vertices {
                if let Some(normal) = mesh.normals.get(v as usize) {
                    values.extend_from_slice(normal);
                }
                if let Some(uv) = mesh.uvs.get(v as usize) {
                    values.extend_from_slice(uv);
                }
            }
            meshopt::simplify_with_attributes_and_locks(
                &self.indices,
                &adapter,
                &values,
                &[1.0; 5][..components],
                components * size_of::<f32>(),
                &self.locks,
                count,
                options.max_error,
                flags,
                Some(&mut error),
            )
        };
        if !error.is_finite() {
            return Err(LodError::NumericRange);
        }
        Ok((indices, error))
    }

    pub(super) fn preserves_features(&self, indices: &[u32]) -> bool {
        let mut referenced = vec![false; self.vertices.len()];
        let mut regions = HashSet::new();
        let mut boundary = HashSet::new();
        for t in indices.as_chunks::<3>().0.iter() {
            if !self.regions.is_empty() {
                let region = self.region(t[0]);
                if self.region(t[1]) != region || self.region(t[2]) != region {
                    return false;
                }
                regions.insert(region);
            }
            for &v in t {
                referenced[v as usize] = true;
            }
            for edge in edges(t) {
                if self.protected_edges.contains(&edge) && !boundary.insert(edge) {
                    return false;
                }
            }
        }
        regions == self.regions
            && boundary.len() == self.protected_edges.len()
            && self
                .locks
                .iter()
                .zip(referenced)
                .all(|(locked, used)| !locked || used)
    }
}
