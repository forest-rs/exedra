// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::{Aabb3, ClearanceIndex, Entry, Error, Query, nearby_distance};
use alloc::vec::Vec;

#[derive(Debug)]
pub(super) struct Node {
    bounds: Aabb3,
    parent: usize,
    kind: Kind,
}

#[derive(Debug, Copy, Clone)]
enum Kind {
    Leaf(usize),
    Branch([usize; 2]),
}

// Median splits keep both recursion depth and ancestor counts logarithmic
// even when every occurrence has the same center.
pub(super) fn build(
    nodes: &mut Vec<Node>,
    entries: &mut [Entry<'_>],
    rows: &mut [(usize, Aabb3)],
    parent: usize,
) -> usize {
    let mut bounds = Aabb3::EMPTY;
    for (_, b) in rows.iter() {
        bounds.union(b);
    }
    let id = nodes.len();
    nodes.push(Node {
        bounds,
        parent,
        kind: Kind::Leaf(rows[0].0),
    });
    if rows.len() == 1 {
        entries[rows[0].0].leaf = id;
    } else {
        let axis = (0..3)
            .max_by(|&i, &j| {
                let width = |i: usize| bounds.max[i] - bounds.min[i];
                width(i).total_cmp(&width(j))
            })
            .unwrap();
        let key = |b: &Aabb3| b.min[axis] + b.max[axis];
        let mid = rows.len() / 2;
        rows.select_nth_unstable_by(mid, |(i, a), (j, b)| {
            key(a).total_cmp(&key(b)).then(i.cmp(j))
        });
        let (l, r) = rows.split_at_mut(mid);
        nodes[id].kind = Kind::Branch([build(nodes, entries, l, id), build(nodes, entries, r, id)]);
    }
    id
}

impl ClearanceIndex<'_> {
    pub(super) fn refit(&mut self, mut id: usize, bounds: Aabb3) -> usize {
        self.nodes[id].bounds = bounds;
        let mut count = 1;
        while id != 0 {
            id = self.nodes[id].parent;
            let Kind::Branch([l, r]) = self.nodes[id].kind else {
                unreachable!()
            };
            let mut bounds = self.nodes[l].bounds;
            bounds.union(&self.nodes[r].bounds);
            self.nodes[id].bounds = bounds;
            count += 1;
        }
        count
    }
}

impl Query<'_, '_> {
    // Each distinct pair splits at exactly one common ancestor. A focused
    // query starts with the selected leaf against the root instead.
    pub(super) fn visit(&mut self, a: usize, b: usize) -> Result<(), Error> {
        let nodes = &self.index.nodes;
        if a == b {
            if let Kind::Branch([l, r]) = nodes[a].kind {
                self.visit(l, l)?;
                self.visit(r, r)?;
                self.visit(l, r)?;
            }
            return Ok(());
        }
        self.charge_box()?;
        if nearby_distance(&nodes[a].bounds, &nodes[b].bounds, self.clearance).is_none() {
            return Ok(());
        }
        match (nodes[a].kind, nodes[b].kind) {
            (Kind::Leaf(i), Kind::Leaf(j)) => self.measure(i.min(j), i.max(j)),
            (Kind::Branch(children), _) => {
                for child in children {
                    self.visit(b, child)?;
                }
                Ok(())
            }
            (_, Kind::Branch([l, r])) => {
                self.visit(a, l)?;
                self.visit(a, r)
            }
        }
    }
}
