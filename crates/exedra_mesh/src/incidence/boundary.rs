// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::{IndexedEdgeKind, IndexedEdgeUse, IndexedEdges};
use alloc::vec;
use alloc::vec::Vec;
use hashbrown::HashMap;

/// One end of a boundary walk, using labels after optional remapping.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BoundaryEndpoint {
    /// Vertex label.
    pub label: u32,
    /// Number of incident boundary edges. One means a loose end, two a
    /// loop seed, and three or more a branch with ambiguous continuation.
    pub degree: usize,
}

/// A maximal boundary chain or a loop without branches.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct IndexedBoundaryPath<'a> {
    /// First label in traversal order.
    pub start: BoundaryEndpoint,
    /// Last label. A chain can return to the branch where it started.
    pub end: BoundaryEndpoint,
    /// Original directed uses in traversal order. A use can point against
    /// the walk. Its source always identifies the original outgoing corner.
    pub uses: &'a [IndexedEdgeUse],
}

impl IndexedBoundaryPath<'_> {
    /// Whether every vertex in the walk has exactly two incident boundary edges.
    pub fn is_loop(&self) -> bool {
        self.start.degree == 2
    }

    /// Walk labels including the final endpoint. A loop repeats its first label.
    pub fn labels(&self) -> impl Iterator<Item = u32> + '_ {
        core::iter::once(self.start.label).chain(self.uses.iter().scan(self.start.label, |v, e| {
            *v = other(e, *v);
            Some(*v)
        }))
    }
}

fn other(edge: &IndexedEdgeUse, label: u32) -> u32 {
    if edge.from == label {
        edge.to
    } else {
        edge.from
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
struct Path {
    start: BoundaryEndpoint,
    end: BoundaryEndpoint,
    range: core::ops::Range<usize>,
}

/// All single-use edges grouped into deterministic walks.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct IndexedBoundaryPaths {
    paths: Vec<Path>,
    uses: Vec<IndexedEdgeUse>,
}

impl IndexedBoundaryPaths {
    /// Visit chains followed by loops, borrowing the original source uses.
    pub fn paths(&self) -> impl ExactSizeIterator<Item = IndexedBoundaryPath<'_>> {
        self.paths.iter().map(|path| IndexedBoundaryPath {
            start: path.start,
            end: path.end,
            uses: &self.uses[path.range.clone()],
        })
    }
}

#[derive(Default, Clone)]
struct Incident {
    degree: usize,
    // Used only at degree two. Cancelling the incoming edge ID leaves
    // the outgoing one, without needing a list for each label.
    edge_xor: usize,
}

// Only index by label when the table fits in one entry per boundary edge.
// A small perimeter on a large sheet and sparse remaps use the sparse path.
enum Adjacency {
    Dense(Vec<Incident>),
    Sparse(HashMap<u32, Incident>),
}

impl Adjacency {
    fn new(edges: &[&IndexedEdgeUse]) -> Self {
        let mut table = if edges
            .iter()
            .all(|e| usize::try_from(e.from.max(e.to)).is_ok_and(|v| v < edges.len()))
        {
            Self::Dense(vec![Incident::default(); edges.len()])
        } else {
            Self::Sparse(HashMap::with_capacity(edges.len()))
        };
        for (id, edge) in edges.iter().enumerate() {
            for label in [edge.from, edge.to] {
                let entry = match &mut table {
                    Self::Dense(rows) => &mut rows[label as usize],
                    Self::Sparse(rows) => rows.entry(label).or_default(),
                };
                entry.edge_xor ^= id;
                entry.degree += 1;
            }
        }
        table
    }

    fn at(&self, label: u32) -> &Incident {
        match self {
            Self::Dense(rows) => &rows[label as usize],
            Self::Sparse(rows) => &rows[&label],
        }
    }

    fn cycles_only(&self) -> bool {
        match self {
            Self::Dense(rows) => rows.iter().all(|v| matches!(v.degree, 0 | 2)),
            Self::Sparse(rows) => rows.values().all(|v| v.degree == 2),
        }
    }
}

impl IndexedEdges {
    /// Trace the undirected graph of [`IndexedEdgeKind::Boundary`] edges.
    ///
    /// A walk continues only at labels with exactly two incident boundary
    /// edges. At a branch, each arriving walk stops, even if it came back to
    /// its starting label. Every boundary edge appears once. The source face
    /// winding never decides traversal direction.
    ///
    /// Chains start in sorted endpoint-pair order among edges touching a loose
    /// end or branch. If both endpoints qualify, start at the smaller one.
    /// Remaining loops start on their smallest pair in ascending direction.
    ///
    /// These walks describe connectivity of the single-use edges alone.
    /// They cannot establish that a loop bounds a hole or even belongs to a
    /// single surface. Check [`Self::vertex_fans`] and the other edge classes
    /// before attempting a repair. Additional storage is linear in boundary
    /// edges, independent of the largest vertex label.
    ///
    /// ```
    /// use exedra_mesh::{PartitionIndices, inspect_indexed_edges};
    ///
    /// let report = inspect_indexed_edges([[0, 1, 2], [0, 3, 4]], PartitionIndices::Original(5))?;
    /// let boundary = report.boundary_paths();
    /// assert_eq!(boundary.paths().len(), 2);
    /// for path in boundary.paths() {
    ///     assert!(!path.is_loop());
    ///     assert_eq!(path.start, path.end);
    ///     assert_eq!((path.start.label, path.start.degree), (0, 4));
    /// }
    /// let fans = report.vertex_fans();
    /// assert_eq!(fans.vertices().next().unwrap().fans().len(), 2);
    /// # Ok::<(), exedra_mesh::PartitionError>(())
    /// ```
    pub fn boundary_paths(&self) -> IndexedBoundaryPaths {
        let edges: Vec<_> = self
            .edges()
            .filter(|e| e.kind == IndexedEdgeKind::Boundary)
            .map(|e| &e.uses[0])
            .collect();
        let incident = Adjacency::new(&edges);
        let endpoint = |label| BoundaryEndpoint {
            label,
            degree: incident.at(label).degree,
        };
        let mut used = vec![false; edges.len()];
        let mut uses = Vec::with_capacity(edges.len());
        let mut paths = Vec::new();
        // Starting on a degree-two interior edge could split a chain. Start
        // all chains first. The remaining components are simple cycles.
        for cycles in [false, true] {
            if !cycles && incident.cycles_only() {
                continue;
            }
            for (seed, edge) in edges.iter().enumerate() {
                if used[seed] {
                    continue;
                }
                let [lo, hi] = edge.endpoints();
                let start = if cycles || incident.at(lo).degree != 2 {
                    endpoint(lo)
                } else if incident.at(hi).degree != 2 {
                    endpoint(hi)
                } else {
                    continue;
                };
                let begin = uses.len();
                let mut label = start.label;
                let mut current = seed;
                loop {
                    used[current] = true;
                    let edge = edges[current];
                    uses.push(*edge);
                    label = other(edge, label);
                    let links = incident.at(label);
                    if links.degree != 2 || label == start.label {
                        break;
                    }
                    current ^= links.edge_xor;
                }
                paths.push(Path {
                    start,
                    end: endpoint(label),
                    range: begin..uses.len(),
                });
            }
        }
        IndexedBoundaryPaths { paths, uses }
    }
}

#[cfg(test)]
mod tests;
