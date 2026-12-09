// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Dense per-element side tables for Boolean stages.
//!
//! Classification and stitching visit every face and corner of the split
//! operands. Keying that state by hashed generational IDs dominated those
//! stages; live elements of one mesh never share an arena slot, so while a
//! mesh is not edited its slot index alone identifies an element.

use alloc::vec::Vec;

/// Values keyed by arena slot index (`VertexId::index()`,
/// `FaceId::index()`) for elements of one mesh that is not edited while the
/// table is in use. The table grows on insert; absent slots read as `None`.
#[derive(Clone, Debug)]
pub(super) struct SlotTable<T> {
    values: Vec<Option<T>>,
}

impl<T> Default for SlotTable<T> {
    fn default() -> Self {
        Self { values: Vec::new() }
    }
}

impl<T: Copy> SlotTable<T> {
    pub(super) fn get(&self, slot: u32) -> Option<T> {
        self.values.get(slot as usize).copied().flatten()
    }

    pub(super) fn contains(&self, slot: u32) -> bool {
        self.get(slot).is_some()
    }

    pub(super) fn insert(&mut self, slot: u32, value: T) {
        let slot = slot as usize;
        if slot >= self.values.len() {
            self.values.resize_with(slot + 1, || None);
        }
        self.values[slot] = Some(value);
    }

    /// Returns the value at `slot`, inserting `make()` first when absent.
    pub(super) fn get_or_insert_with(&mut self, slot: u32, make: impl FnOnce() -> T) -> T {
        if let Some(value) = self.get(slot) {
            return value;
        }
        let value = make();
        self.insert(slot, value);
        value
    }
}
