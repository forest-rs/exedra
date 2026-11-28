// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Phase-local half-edge lookup for Boolean construction.
//!
//! The Boolean stitcher repeatedly asks whether two already-known
//! vertices share an edge. Walking every face for each query made those
//! identity lookups quadratic in otherwise linear construction phases. This
//! private index maps both directed half-edges of every undirected edge and is
//! used only while the owning mesh is stable.

use hashbrown::HashMap;

use exedra_mesh::{HalfEdgeId, Mesh, VertexId};

#[derive(Clone, Debug, Default)]
pub(super) struct HalfEdgeIndex {
    directed: HashMap<(VertexId, VertexId), HalfEdgeId>,
}

impl HalfEdgeIndex {
    pub(super) fn build(mesh: &Mesh) -> Self {
        let mut index = Self {
            directed: HashMap::with_capacity(mesh.half_edge_count()),
        };
        for half_edge in mesh.half_edges() {
            index.insert_live(mesh, half_edge);
        }
        index
    }

    pub(super) fn find(&self, from: VertexId, to: VertexId) -> Option<HalfEdgeId> {
        self.directed
            .get(&(from, to))
            .copied()
            .or_else(|| self.directed.get(&(to, from)).copied())
    }

    fn insert_live(&mut self, mesh: &Mesh, half_edge: HalfEdgeId) {
        let Some(from) = mesh.from_vertex(half_edge) else {
            return;
        };
        let Some(to) = mesh.to_vertex(half_edge) else {
            return;
        };
        let _ = self.directed.insert((from, to), half_edge);
    }
}
