// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Pooled per-vertex buckets for the edit session's outgoing index.
//!
//! The index keeps each vertex's outgoing half-edges in a small ordered
//! bucket that edits patch in place. One heap vector per vertex made building
//! the index allocate (and later free) once per vertex, which dominated the
//! build on large meshes. Buckets instead live in one shared pool: a build
//! lays them out back to back at their exact size, and a bucket that outgrows
//! its capacity moves to the end of the pool with room to grow, leaving its
//! old span unused until the next build.

use alloc::vec::Vec;

use super::OutgoingAdj;

/// One vertex slot's span in the pool.
#[derive(Copy, Clone, Debug, Default)]
struct Span {
    start: u32,
    len: u32,
    capacity: u32,
}

impl Span {
    fn range(self) -> core::ops::Range<usize> {
        self.start as usize..(self.start + self.len) as usize
    }
}

/// Ordered outgoing-edge buckets keyed by vertex arena slot.
#[derive(Clone, Debug, Default)]
pub(crate) struct OutgoingBuckets {
    pool: Vec<OutgoingAdj>,
    spans: Vec<Span>,
}

impl OutgoingBuckets {
    /// Lays out empty buckets with exactly `capacity[slot]` room each.
    pub(super) fn with_capacities(capacities: impl ExactSizeIterator<Item = u32>) -> Self {
        let mut spans = Vec::with_capacity(capacities.len());
        let mut start = 0_u32;
        for capacity in capacities {
            spans.push(Span {
                start,
                len: 0,
                capacity,
            });
            start = start
                .checked_add(capacity)
                .expect("outgoing index pool fits u32");
        }
        Self {
            pool: alloc::vec![OutgoingAdj::PLACEHOLDER; start as usize],
            spans,
        }
    }

    /// Adds empty buckets until `slot_count` slots exist.
    pub(super) fn ensure_slots(&mut self, slot_count: usize) {
        if self.spans.len() < slot_count {
            self.spans.resize(slot_count, Span::default());
        }
    }

    /// The bucket for `slot`; empty when the slot has none.
    pub(super) fn get(&self, slot: usize) -> &[OutgoingAdj] {
        self.spans
            .get(slot)
            .map_or(&[], |span| &self.pool[span.range()])
    }

    /// The bucket for an existing `slot`, mutably.
    pub(super) fn get_mut(&mut self, slot: usize) -> &mut [OutgoingAdj] {
        let span = self.spans[slot];
        &mut self.pool[span.range()]
    }

    /// Inserts `entry` at `position` in the bucket for an existing `slot`.
    pub(super) fn insert(&mut self, slot: usize, position: usize, entry: OutgoingAdj) {
        let mut span = self.spans[slot];
        if span.len == span.capacity {
            // Move the bucket to the end of the pool with room to grow.
            let capacity = (span.capacity * 2).max(4);
            let start = u32::try_from(self.pool.len()).expect("outgoing index pool fits u32");
            self.pool.extend_from_within(span.range());
            self.pool.resize(
                self.pool.len() + (capacity - span.len) as usize,
                OutgoingAdj::PLACEHOLDER,
            );
            span.start = start;
            span.capacity = capacity;
        }
        span.len += 1;
        self.spans[slot] = span;
        let bucket = &mut self.pool[span.range()];
        bucket.copy_within(position..bucket.len() - 1, position + 1);
        bucket[position] = entry;
    }

    /// Removes and returns the entry at `position` in the bucket for `slot`.
    pub(super) fn remove(&mut self, slot: usize, position: usize) -> OutgoingAdj {
        let span = self.spans[slot];
        let bucket = &mut self.pool[span.range()];
        let entry = bucket[position];
        bucket.copy_within(position + 1.., position);
        self.spans[slot].len -= 1;
        entry
    }

    /// Appends `entry` to the bucket for an existing `slot`, which must have
    /// spare capacity (as laid out by [`Self::with_capacities`]).
    pub(super) fn push_within_capacity(&mut self, slot: usize, entry: OutgoingAdj) {
        let span = &mut self.spans[slot];
        debug_assert!(span.len < span.capacity, "bucket was sized by valence");
        self.pool[(span.start + span.len) as usize] = entry;
        span.len += 1;
    }

    /// Every bucket's entries in vertex-slot order.
    pub(super) fn iter(&self) -> impl Iterator<Item = &OutgoingAdj> + '_ {
        (0..self.spans.len()).flat_map(|slot| self.get(slot))
    }
}

#[cfg(test)]
mod tests {
    use alloc::vec::Vec;
    use core::num::NonZeroU32;

    use super::*;
    use crate::{FaceId, HalfEdgeId, Id, VertexId};

    fn entry(from: u32, half_edge: u32) -> OutgoingAdj {
        let id = |index| Id::new(index, NonZeroU32::MIN);
        OutgoingAdj {
            from: VertexId::from(id(from)),
            to: VertexId::INVALID,
            half_edge: HalfEdgeId::from(id(half_edge)),
            face: FaceId::OUTSIDE,
        }
    }

    fn half_edges(buckets: &OutgoingBuckets, slot: usize) -> Vec<u32> {
        buckets
            .get(slot)
            .iter()
            .map(|entry| entry.half_edge.index())
            .collect()
    }

    #[test]
    fn buckets_grow_out_of_place_and_keep_their_order() {
        let mut buckets = OutgoingBuckets::with_capacities([2, 0, 1].into_iter());
        buckets.push_within_capacity(0, entry(0, 10));
        buckets.push_within_capacity(0, entry(0, 30));
        buckets.push_within_capacity(2, entry(2, 5));

        // Full bucket 0 relocates; empty bucket 1 gets its first span.
        buckets.insert(0, 1, entry(0, 20));
        buckets.insert(1, 0, entry(1, 7));
        buckets.ensure_slots(5);
        buckets.insert(4, 0, entry(4, 9));
        assert_eq!(half_edges(&buckets, 0), [10, 20, 30]);
        assert_eq!(half_edges(&buckets, 1), [7]);
        assert_eq!(half_edges(&buckets, 2), [5]);
        assert!(buckets.get(3).is_empty());
        assert!(buckets.get(9).is_empty());

        assert_eq!(buckets.remove(0, 0).half_edge.index(), 10);
        buckets.get_mut(0)[1] = entry(0, 31);
        assert_eq!(half_edges(&buckets, 0), [20, 31]);
        let all: Vec<_> = buckets
            .iter()
            .map(|entry| entry.half_edge.index())
            .collect();
        assert_eq!(all, [20, 31, 7, 5, 9]);
    }
}
