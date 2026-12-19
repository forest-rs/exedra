// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Edge occurrences in indexed polygon loops, including malformed boundaries.

use crate::{PartitionError, PartitionIndices, SourceCorner};

/// One directed use of an edge. Endpoints are labels after optional remapping.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct IndexedEdgeUse {
    /// Label at the outgoing corner.
    pub from: u32,
    /// Label at the next corner, wrapping to zero for the closing edge.
    pub to: u32,
    /// Original face and local outgoing corner, before any remapping.
    pub source: SourceCorner,
}

impl IndexedEdgeUse {
    pub(crate) fn endpoints(&self) -> [u32; 2] {
        [self.from.min(self.to), self.from.max(self.to)]
    }
}

pub(crate) fn sort_edges(edges: &mut [IndexedEdgeUse]) {
    edges.sort_unstable_by_key(|e| (e.endpoints(), e.source.face, e.source.corner));
}

pub(crate) fn groups(edges: &[IndexedEdgeUse]) -> impl Iterator<Item = &[IndexedEdgeUse]> {
    edges.chunk_by(|a, b| a.endpoints() == b.endpoints())
}

pub(crate) fn repeated(uses: &[IndexedEdgeUse]) -> Option<[SourceCorner; 2]> {
    uses.windows(2)
        .find(|pair| pair[0].source.face == pair[1].source.face)
        .map(|pair| [pair[0].source, pair[1].source])
}

/// Visit outgoing edges in source order, checking indices before label lookup.
/// The closing edge reuses the first validated label.
pub(crate) fn visit_loop<I: Copy + Into<i64>, E>(
    corners: &[I],
    face: usize,
    indices: PartitionIndices<'_>,
    invalid: impl Fn(PartitionError) -> E,
    mut visit: impl FnMut(IndexedEdgeUse) -> Result<(), E>,
) -> Result<(), E> {
    let vertex_count = match indices {
        PartitionIndices::Original(n) => n,
        PartitionIndices::Remapped(labels) => labels.len(),
    };
    let label = |corner: usize, value: I| {
        let index = value.into();
        let i = u32::try_from(index)
            .ok()
            .filter(|&i| usize::try_from(i).is_ok_and(|i| i < vertex_count))
            .ok_or_else(|| {
                invalid(PartitionError {
                    face,
                    corner,
                    index,
                    vertex_count,
                })
            })?;
        Ok(match indices {
            PartitionIndices::Original(_) => i,
            PartitionIndices::Remapped(labels) => labels[i as usize],
        })
    };
    let Some((&start, rest)) = corners.split_first() else {
        return Ok(());
    };
    let first = label(0, start)?;
    let mut from = first;
    for (corner, &raw) in rest.iter().enumerate() {
        let to = label(corner + 1, raw)?;
        visit(IndexedEdgeUse {
            from,
            to,
            source: SourceCorner { face, corner },
        })?;
        from = to;
    }
    visit(IndexedEdgeUse {
        from,
        to: first,
        source: SourceCorner {
            face,
            corner: rest.len(),
        },
    })
}
