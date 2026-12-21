// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! The assembly model: parts, instances, identity, and material binding.
//!
//! An [`Assembly`] registers [`PartDef`] values under opaque frontend keys
//! and arranges [`Instance`] values of them in a tree. Structure is
//! append-mostly and validated at every mutation: parents must already
//! exist (cycles are impossible by construction), sibling keys are unique,
//! and slot references are checked against the part's slot table.
//!
//! Material binding is pure structure: rebinding a slot never touches
//! geometry, so compiled tessellations survive any number of binding edits.

use alloc::string::{String, ToString};
use alloc::vec::Vec;

use exedra_constructive::ir::{Placement3, Recipe};
use hashbrown::HashMap;

mod append;
mod indexed;
mod lod;
mod placement_set;
mod siblings;
mod visit;
pub use append::AppendMap;
pub use indexed::IndexedAssembly;
pub use lod::LodLevel;
pub use placement_set::{PlacementPath, PlacementSet, PlacementSetId};
pub use visit::PlacedPart;

use siblings::{Records, Sibling, SiblingIndex};

#[cfg(test)]
mod frame_tests;

/// A placed occurrence of a part that binds materials: one instance or a
/// placement set.
#[derive(Copy, Clone, Debug, Eq, Hash, PartialEq)]
pub enum Occurrence {
    /// A single instance.
    Instance(InstanceId),
    /// Every placement of a placement set.
    PlacementSet(PlacementSetId),
}

/// Input-local part handle, owned by the independent compilation service.
pub use exedra_compile::PartId;

/// Index of an instance within an [`Assembly`].
///
/// Handles are only meaningful for the assembly that produced them; they
/// are *not* identity across re-evaluations — instance paths are.
#[derive(Copy, Clone, Debug, Eq, Hash, Ord, PartialEq, PartialOrd)]
pub struct InstanceId(pub u32);

/// Geometry sources and unresolved material-slot indices.
pub use exedra_compile::{PartSource, SlotIndex};

/// A part definition: geometry source plus declared material slots.
///
/// Slots are declared names. Recipe bodies carry authored slots; regions
/// without an authored slot can use [`PartDef::region_slot`] as fallback.
/// Instances bind slots to opaque material keys; parts may carry default
/// keys per slot.
/// Compilable parts retain source identity for compilation and snapshot
/// validation. Installing or replacing a source computes its identity.
#[derive(Clone, Debug)]
pub struct PartDef<S = exedra_compile::PreparedSource> {
    key: String,
    source: S,
    slots: Vec<String>,
    /// `(region, slot)` pairs sorted by region.
    region_slots: Vec<(u32, SlotIndex)>,
    default_slot: Option<SlotIndex>,
    /// Per-slot default material key, indexed by slot.
    default_materials: Vec<Option<String>>,
    /// Level-of-detail chain, finest first; empty when the part has none.
    lods: Vec<LodLevel>,
}

impl PartDef {
    /// The geometry source.
    #[must_use]
    pub fn source(&self) -> &PartSource {
        self.source.source()
    }

    pub(crate) fn prepared_source(&self) -> &exedra_compile::PreparedSource {
        &self.source
    }

    pub(crate) fn source_fingerprint(&self) -> crate::compile::PartFingerprint {
        self.source.fingerprint()
    }
}

impl<S> PartDef<S> {
    /// The opaque frontend key this part was registered under.
    #[must_use]
    pub fn key(&self) -> &str {
        &self.key
    }

    /// Declared slot names, in slot-index order.
    #[must_use]
    pub fn slots(&self) -> &[String] {
        &self.slots
    }

    /// Looks up a slot index by name.
    #[must_use]
    pub fn slot_index(&self, name: &str) -> Option<SlotIndex> {
        self.slots
            .iter()
            .position(|s| s == name)
            .map(|i| SlotIndex(crate::len_u32(i)))
    }

    /// The slot a tessellation region resolves to: an explicit region
    /// mapping if present, else the part default slot, else none.
    #[must_use]
    pub fn region_slot(&self, region: u32) -> Option<SlotIndex> {
        match self.region_slots.binary_search_by_key(&region, |e| e.0) {
            Ok(i) => Some(self.region_slots[i].1),
            Err(_) => self.default_slot,
        }
    }

    /// All explicit region-to-slot mappings, sorted by region.
    #[must_use]
    pub fn region_slots(&self) -> &[(u32, SlotIndex)] {
        &self.region_slots
    }

    /// The part-wide default slot for unmapped regions, if set.
    #[must_use]
    pub fn default_slot(&self) -> Option<SlotIndex> {
        self.default_slot
    }

    /// Per-slot default material keys, indexed by slot.
    #[must_use]
    pub fn default_materials(&self) -> &[Option<String>] {
        &self.default_materials
    }

    /// The part-default material key for a slot, if any.
    #[must_use]
    pub fn default_material(&self, slot: SlotIndex) -> Option<&str> {
        self.default_materials
            .get(slot.0 as usize)
            .and_then(|m| m.as_deref())
    }
}

/// A spatial frame in the instance tree, optionally placing a part.
#[derive(Clone, Debug)]
pub struct Instance {
    key: String,
    part: Option<PartId>,
    parent: Option<InstanceId>,
    placement: Placement3,
    /// `(slot, material key)` pairs sorted by slot.
    bindings: Vec<(SlotIndex, String)>,
    /// Opaque metadata pairs in insertion order (last write per key wins).
    metadata: Vec<(String, String)>,
    children: Vec<InstanceId>,
    placement_sets: Vec<PlacementSetId>,
}

impl Instance {
    /// The frontend-supplied key, unique among this instance's siblings.
    #[must_use]
    pub fn key(&self) -> &str {
        &self.key
    }

    /// The part this instance places, or `None` for a geometry-free frame.
    #[must_use]
    pub fn part(&self) -> Option<PartId> {
        self.part
    }

    /// The parent instance, or `None` for a root.
    #[must_use]
    pub fn parent(&self) -> Option<InstanceId> {
        self.parent
    }

    /// The placement relative to the parent (or to the world for roots).
    #[must_use]
    pub fn placement(&self) -> &Placement3 {
        &self.placement
    }

    /// Slot bindings sorted by slot index.
    #[must_use]
    pub fn bindings(&self) -> &[(SlotIndex, String)] {
        &self.bindings
    }

    /// The material key this instance binds to `slot`, if any.
    #[must_use]
    pub fn binding(&self, slot: SlotIndex) -> Option<&str> {
        match self.bindings.binary_search_by_key(&slot, |b| b.0) {
            Ok(i) => Some(&self.bindings[i].1),
            Err(_) => None,
        }
    }

    /// Opaque metadata pairs in insertion order.
    #[must_use]
    pub fn metadata(&self) -> &[(String, String)] {
        &self.metadata
    }

    /// Child instances in insertion order.
    #[must_use]
    pub fn children(&self) -> &[InstanceId] {
        &self.children
    }

    /// Placement sets under this instance, in insertion order.
    #[must_use]
    pub fn placement_sets(&self) -> &[PlacementSetId] {
        &self.placement_sets
    }
}

/// The stable identity of an instance: its key path from the root.
///
/// # Identity contract
///
/// The path — not any index or handle — is the identity of a placed part.
/// External runtimes must supply keys that are stable across
/// re-evaluations of their specifications; in exchange, consumers may
/// treat equal paths as "the same logical part" for diffing, selection
/// persistence, and incremental updates, regardless of sibling order or
/// geometry changes. Keys never contain `/` or `#`, so the `Display` form
/// (`root/child/leaf`) is unambiguous, and a placement in a set is addressed as
/// [`PlacementPath`] `root/set#index`.
#[derive(Clone, Debug, Default, Eq, Hash, Ord, PartialEq, PartialOrd)]
pub struct InstancePath(pub Vec<String>);

impl InstancePath {
    /// Builds a path from key segments.
    #[must_use]
    pub fn from_segments(segments: &[&str]) -> Self {
        Self(segments.iter().map(|s| (*s).to_string()).collect())
    }

    /// The key segments from root to instance.
    #[must_use]
    pub fn segments(&self) -> &[String] {
        &self.0
    }
}

impl core::fmt::Display for InstancePath {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        for (i, seg) in self.0.iter().enumerate() {
            if i > 0 {
                f.write_str("/")?;
            }
            f.write_str(seg)?;
        }
        Ok(())
    }
}

/// Typed assembly mutation/lookup failure.
#[derive(Clone, Debug, Eq, PartialEq)]
#[non_exhaustive]
pub enum AssemblyError {
    /// A part with this key is already registered.
    DuplicatePartKey(String),
    /// The part handle does not refer to a registered part.
    UnknownPart(PartId),
    /// The instance handle does not refer to an existing instance.
    UnknownInstance(InstanceId),
    /// The parent already has a child with this key.
    DuplicateChildKey {
        /// The parent (or `None` for the root level).
        parent: Option<InstanceId>,
        /// The offending key.
        key: String,
    },
    /// Keys must be non-empty and must not contain `/` or `#`.
    InvalidKey(String),
    /// The part does not declare a slot with this name.
    UnknownSlot {
        /// The part whose slot table was consulted.
        part: PartId,
        /// The unknown slot name.
        slot: String,
    },
    /// A slot name appears twice in a declaration.
    DuplicateSlot(String),
    /// The placement contains non-finite values.
    NonFinitePlacement,
    /// A material binding requires a part, but this instance is a frame.
    NoPart(InstanceId),
    /// Appending would exceed the representable part or instance handles.
    CapacityExceeded,
    /// The placement-set handle does not refer to an existing set.
    UnknownPlacementSet(PlacementSetId),
    /// Per-placement data must have one entry per placement.
    PlacementDataLength {
        /// The set's placement count.
        expected: usize,
        /// The supplied entry count.
        found: usize,
    },
    /// A per-placement tint contains non-finite values.
    NonFiniteTint,
    /// A placement set must place its part at least once.
    EmptyPlacementSet,
    /// A level-of-detail chain breaks its rules.
    InvalidLods {
        /// The part whose chain was rejected.
        part: PartId,
        /// Which rule the chain breaks.
        reason: &'static str,
    },
}

impl core::fmt::Display for AssemblyError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::DuplicatePartKey(key) => write!(f, "part key {key:?} already registered"),
            Self::UnknownPart(id) => write!(f, "unknown part {id:?}"),
            Self::UnknownInstance(id) => write!(f, "unknown instance {id:?}"),
            Self::DuplicateChildKey { parent, key } => {
                write!(f, "parent {parent:?} already has a child keyed {key:?}")
            }
            Self::InvalidKey(key) => {
                write!(f, "key {key:?} is empty or contains `/` or `#`")
            }
            Self::UnknownSlot { part, slot } => {
                write!(f, "part {part:?} declares no slot named {slot:?}")
            }
            Self::DuplicateSlot(slot) => write!(f, "slot {slot:?} declared twice"),
            Self::NonFinitePlacement => write!(f, "placement contains non-finite values"),
            Self::NoPart(instance) => write!(f, "frame {instance:?} has no material slots"),
            Self::CapacityExceeded => write!(f, "assembly handle capacity exceeded"),
            Self::UnknownPlacementSet(id) => write!(f, "unknown placement set {id:?}"),
            Self::PlacementDataLength { expected, found } => {
                write!(
                    f,
                    "expected {expected} per-placement entries, found {found}"
                )
            }
            Self::NonFiniteTint => write!(f, "placement tint contains non-finite values"),
            Self::EmptyPlacementSet => write!(f, "placement set has no placements"),
            Self::InvalidLods { part, reason } => {
                write!(
                    f,
                    "invalid level-of-detail chain on part {part:?}: {reason}"
                )
            }
        }
    }
}

impl core::error::Error for AssemblyError {}

/// A validated scene of parts and their placements.
///
/// Use [`Assembly::new`] for compilation or [`Assembly::indexed`] to borrow
/// polygon buffers for inspection. Both share the same hierarchy, paths,
/// placement sets and material bindings. The source type is fixed per tree.
///
/// All iteration orders are deterministic (registration/insertion order);
/// the internal key lookup map is never iterated.
#[derive(Clone, Debug)]
pub struct Assembly<S = exedra_compile::PreparedSource> {
    parts: Vec<PartDef<S>>,
    part_lookup: HashMap<String, PartId>,
    instances: Vec<Instance>,
    roots: Vec<InstanceId>,
    placement_sets: Vec<PlacementSet>,
    root_placement_sets: Vec<PlacementSetId>,
    /// `(parent, key)` lookup over instances and placement sets.
    siblings: SiblingIndex,
    /// Monotonic content generation: bumped by every part-content change
    /// (not by binding or metadata edits).
    content_generation: u64,
}

impl Default for Assembly {
    fn default() -> Self {
        Self::empty()
    }
}

impl Assembly {
    /// Creates an empty assembly.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Registers a recipe-backed part; slots come from the recipe's slot
    /// table. Slot declarations do not assign geometry. Authored node bindings
    /// supply per-body slots; use explicit region/default mappings for fallback.
    ///
    /// # Errors
    ///
    /// Fails on a duplicate or invalid key.
    pub fn add_recipe_part(&mut self, key: &str, recipe: Recipe) -> Result<PartId, AssemblyError> {
        let slots = recipe.slots().to_vec();
        self.add_part_inner(
            key,
            || exedra_compile::PreparedSource::new(PartSource::Recipe(recipe)),
            slots,
        )
    }

    /// Registers a baked-mesh part with explicitly declared slots.
    /// Computes its content fingerprint, including authored mesh attributes.
    ///
    /// # Errors
    ///
    /// Fails on a duplicate/invalid key or duplicate slot names.
    pub fn add_baked_part(
        &mut self,
        key: &str,
        mesh: exedra_mesh::Mesh,
        slots: &[&str],
    ) -> Result<PartId, AssemblyError> {
        self.add_part_inner(
            key,
            || exedra_compile::PreparedSource::new(PartSource::Baked(mesh)),
            declared_slots(slots)?,
        )
    }

    /// Registers an immutable native model with explicitly declared material slots.
    /// Native geometry and display realization stay separate through compilation.
    /// The legacy v1 interchange refuses native parts explicitly.
    ///
    /// # Errors
    /// Fails on duplicate/invalid part keys or duplicate slot names.
    pub fn add_native_part(
        &mut self,
        key: &str,
        source: exedra_compile::NativeSource,
        slots: &[&str],
    ) -> Result<PartId, AssemblyError> {
        self.add_part_inner(
            key,
            || exedra_compile::PreparedSource::new(PartSource::Native(source)),
            declared_slots(slots)?,
        )
    }

    /// Replaces a part's geometry source, keeping its key and slot
    /// bindings. Slots are re-derived for recipe sources; explicit baked
    /// slot tables are preserved when the name sets match, otherwise the
    /// new recipe's table wins and stale bindings resolve to nothing.
    ///
    /// Content addressing distinguishes the replacement from cached geometry.
    /// Computes the replacement source's content fingerprint before installing it.
    ///
    /// # Errors
    ///
    /// Fails when `part` is unknown.
    pub fn replace_part_source(
        &mut self,
        part: PartId,
        source: PartSource,
    ) -> Result<(), AssemblyError> {
        let def = self
            .parts
            .get_mut(part.0 as usize)
            .ok_or(AssemblyError::UnknownPart(part))?;
        if let PartSource::Recipe(recipe) = &source {
            def.slots = recipe.slots().to_vec();
            def.default_materials.resize(def.slots.len(), None);
        }
        def.source = exedra_compile::PreparedSource::new(source);
        self.content_generation += 1;
        Ok(())
    }
}

fn declared_slots(slots: &[&str]) -> Result<Vec<String>, AssemblyError> {
    let mut names = Vec::with_capacity(slots.len());
    for &name in slots {
        if names.iter().any(|s| s == name) {
            return Err(AssemblyError::DuplicateSlot(name.to_string()));
        }
        names.push(name.to_string());
    }
    Ok(names)
}

impl<S> Assembly<S> {
    fn empty() -> Self {
        Self {
            parts: Vec::new(),
            part_lookup: HashMap::new(),
            instances: Vec::new(),
            roots: Vec::new(),
            placement_sets: Vec::new(),
            root_placement_sets: Vec::new(),
            siblings: SiblingIndex::default(),
            content_generation: 0,
        }
    }

    fn add_part_inner(
        &mut self,
        key: &str,
        source: impl FnOnce() -> S,
        slots: Vec<String>,
    ) -> Result<PartId, AssemblyError> {
        if key.is_empty() {
            return Err(AssemblyError::InvalidKey(key.to_string()));
        }
        if self.part_lookup.contains_key(key) {
            return Err(AssemblyError::DuplicatePartKey(key.to_string()));
        }
        let id = PartId(crate::len_u32(self.parts.len()));
        let default_materials = alloc::vec![None; slots.len()];
        self.parts.push(PartDef {
            key: key.to_string(),
            source: source(),
            slots,
            region_slots: Vec::new(),
            default_slot: None,
            default_materials,
            lods: Vec::new(),
        });
        self.part_lookup.insert(key.to_string(), id);
        self.content_generation += 1;
        Ok(id)
    }

    /// The current content generation (bumped by part-content changes
    /// only, never by binding or metadata edits).
    #[must_use]
    pub fn content_generation(&self) -> u64 {
        self.content_generation
    }

    /// Looks up a part definition.
    #[must_use]
    pub fn part(&self, id: PartId) -> Option<&PartDef<S>> {
        self.parts.get(id.0 as usize)
    }

    /// Looks up a part by its registration key.
    #[must_use]
    pub fn part_by_key(&self, key: &str) -> Option<PartId> {
        self.part_lookup.get(key).copied()
    }

    /// All parts in registration order.
    #[must_use]
    pub fn parts(&self) -> &[PartDef<S>] {
        &self.parts
    }

    /// Maps a tessellation region of a part to a fallback slot name.
    /// An authored body slot takes precedence over this mapping.
    ///
    /// # Errors
    ///
    /// Fails when the part or slot is unknown.
    pub fn bind_region_slot(
        &mut self,
        part: PartId,
        region: u32,
        slot: &str,
    ) -> Result<(), AssemblyError> {
        let (def, index) = self.part_slot_mut(part, slot)?;
        match def.region_slots.binary_search_by_key(&region, |e| e.0) {
            Ok(i) => def.region_slots[i].1 = index,
            Err(i) => def.region_slots.insert(i, (region, index)),
        }
        Ok(())
    }

    /// Sets the part-wide fallback slot for geometry without an authored
    /// body slot or explicit region mapping.
    ///
    /// # Errors
    ///
    /// Fails when the part or slot is unknown.
    pub fn set_default_slot(&mut self, part: PartId, slot: &str) -> Result<(), AssemblyError> {
        let (def, index) = self.part_slot_mut(part, slot)?;
        def.default_slot = Some(index);
        Ok(())
    }

    /// Sets a part-default material key for a slot (instances may
    /// override).
    ///
    /// # Errors
    ///
    /// Fails when the part or slot is unknown.
    pub fn set_part_material(
        &mut self,
        part: PartId,
        slot: &str,
        material: &str,
    ) -> Result<(), AssemblyError> {
        let (def, index) = self.part_slot_mut(part, slot)?;
        def.default_materials[index.0 as usize] = Some(material.to_string());
        Ok(())
    }

    fn part_slot_mut(
        &mut self,
        part: PartId,
        slot: &str,
    ) -> Result<(&mut PartDef<S>, SlotIndex), AssemblyError> {
        let def = self
            .parts
            .get_mut(part.0 as usize)
            .ok_or(AssemblyError::UnknownPart(part))?;
        let index = def
            .slot_index(slot)
            .ok_or_else(|| AssemblyError::UnknownSlot {
                part,
                slot: slot.to_string(),
            })?;
        Ok((def, index))
    }

    /// Adds an instance of `part` under `parent` (or as a root when
    /// `parent` is `None`).
    ///
    /// Cycles are impossible by construction: the parent must already
    /// exist, and instances are never re-parented.
    ///
    /// # Errors
    ///
    /// Fails on unknown part/parent, invalid or duplicate sibling key, or
    /// a non-finite placement.
    pub fn add_instance(
        &mut self,
        parent: Option<InstanceId>,
        key: &str,
        part: PartId,
        placement: Placement3,
    ) -> Result<InstanceId, AssemblyError> {
        self.add_instance_inner(parent, key, Some(part), placement)
    }

    /// Adds a geometry-free spatial frame under `parent`, or at the root.
    ///
    /// Frames carry local placements, stable paths and opaque metadata, and can
    /// parent frames or part instances. They register no part and require no
    /// compilation. This is distinct from a part whose evaluated geometry is empty.
    /// Frames have no material slots; bindings belong to geometry-bearing instances.
    ///
    /// # Errors
    ///
    /// Fails on unknown parent, invalid or duplicate sibling key, or a nonfinite
    /// placement. Parents must already exist, so cycles cannot be constructed.
    pub fn add_frame(
        &mut self,
        parent: Option<InstanceId>,
        key: &str,
        placement: Placement3,
    ) -> Result<InstanceId, AssemblyError> {
        self.add_instance_inner(parent, key, None, placement)
    }

    fn add_instance_inner(
        &mut self,
        parent: Option<InstanceId>,
        key: &str,
        part: Option<PartId>,
        placement: Placement3,
    ) -> Result<InstanceId, AssemblyError> {
        validate_key(key)?;
        if let Some(part) = part
            && self.parts.get(part.0 as usize).is_none()
        {
            return Err(AssemblyError::UnknownPart(part));
        }
        if !finite_placement(&placement) {
            return Err(AssemblyError::NonFinitePlacement);
        }
        if let Some(p) = parent
            && self.instances.get(p.0 as usize).is_none()
        {
            return Err(AssemblyError::UnknownInstance(p));
        }
        if self.find_sibling(parent, key).is_some() {
            return Err(AssemblyError::DuplicateChildKey {
                parent,
                key: key.to_string(),
            });
        }
        let id = InstanceId(crate::len_u32(self.instances.len()));
        self.instances.push(Instance {
            key: key.to_string(),
            part,
            parent,
            placement,
            bindings: Vec::new(),
            metadata: Vec::new(),
            children: Vec::new(),
            placement_sets: Vec::new(),
        });
        match parent {
            Some(p) => self.instances[p.0 as usize].children.push(id),
            None => self.roots.push(id),
        }
        self.index_sibling(Sibling::Instance(id));
        Ok(id)
    }

    /// The instance or placement set keyed `key` under `parent`.
    fn find_sibling(&self, parent: Option<InstanceId>, key: &str) -> Option<Sibling> {
        self.siblings.find(self.records(), parent, key)
    }

    /// Indexes a sibling whose record is already stored.
    fn index_sibling(&mut self, sibling: Sibling) {
        let records = Records {
            instances: &self.instances,
            sets: &self.placement_sets,
        };
        self.siblings.insert(records, sibling);
    }

    fn records(&self) -> Records<'_> {
        Records {
            instances: &self.instances,
            sets: &self.placement_sets,
        }
    }

    /// Binds (or rebinds) a slot of an instance to an opaque material key.
    ///
    /// Pure structure: never touches geometry or compiled caches.
    ///
    /// # Errors
    ///
    /// Fails when the instance is unknown, is a geometry-free frame, or its
    /// part declares no such slot.
    pub fn bind_material(
        &mut self,
        instance: InstanceId,
        slot: &str,
        material: &str,
    ) -> Result<(), AssemblyError> {
        let part = self
            .instances
            .get(instance.0 as usize)
            .ok_or(AssemblyError::UnknownInstance(instance))?
            .part
            .ok_or(AssemblyError::NoPart(instance))?;
        let index = self.parts[part.0 as usize]
            .slot_index(slot)
            .ok_or_else(|| AssemblyError::UnknownSlot {
                part,
                slot: slot.to_string(),
            })?;
        let bindings = &mut self.instances[instance.0 as usize].bindings;
        match bindings.binary_search_by_key(&index, |b| b.0) {
            Ok(i) => bindings[i].1 = material.to_string(),
            Err(i) => bindings.insert(i, (index, material.to_string())),
        }
        Ok(())
    }

    /// Sets an opaque metadata entry on an instance (last write wins).
    ///
    /// # Errors
    ///
    /// Fails when the instance is unknown.
    pub fn set_metadata(
        &mut self,
        instance: InstanceId,
        key: &str,
        value: &str,
    ) -> Result<(), AssemblyError> {
        let inst = self
            .instances
            .get_mut(instance.0 as usize)
            .ok_or(AssemblyError::UnknownInstance(instance))?;
        if let Some(entry) = inst.metadata.iter_mut().find(|(k, _)| k == key) {
            entry.1 = value.to_string();
        } else {
            inst.metadata.push((key.to_string(), value.to_string()));
        }
        Ok(())
    }

    /// Looks up an instance.
    #[must_use]
    pub fn instance(&self, id: InstanceId) -> Option<&Instance> {
        self.instances.get(id.0 as usize)
    }

    /// All instances in insertion order.
    #[must_use]
    pub fn instances(&self) -> &[Instance] {
        &self.instances
    }

    /// All instance handles and values in insertion order.
    ///
    /// This is the ID-bearing counterpart to [`Self::instances`]. It avoids
    /// reconstructing opaque handles from slice indices at call sites.
    pub fn instances_with_ids(
        &self,
    ) -> impl DoubleEndedIterator<Item = (InstanceId, &Instance)> + ExactSizeIterator {
        self.instances
            .iter()
            .enumerate()
            .map(|(index, instance)| (InstanceId(crate::len_u32(index)), instance))
    }

    /// Root instances in insertion order.
    #[must_use]
    pub fn roots(&self) -> &[InstanceId] {
        &self.roots
    }

    /// The identity path of an instance (root key first).
    #[must_use]
    pub fn path_of(&self, id: InstanceId) -> Option<InstancePath> {
        let mut segments = Vec::new();
        let mut cursor = Some(id);
        while let Some(c) = cursor {
            let inst = self.instances.get(c.0 as usize)?;
            segments.push(inst.key.clone());
            cursor = inst.parent;
        }
        segments.reverse();
        Some(InstancePath(segments))
    }

    /// Resolves an identity path back to an instance handle.
    #[must_use]
    pub fn resolve_path(&self, path: &InstancePath) -> Option<InstanceId> {
        let mut current = None;
        for segment in &path.0 {
            match self.find_sibling(current, segment)? {
                Sibling::Instance(id) => current = Some(id),
                Sibling::Set(_) => return None,
            }
        }
        current
    }

    /// The material key a slot of an instance resolves to: the instance
    /// binding when present, else the part default.
    #[must_use]
    pub fn resolved_material(&self, instance: InstanceId, slot: SlotIndex) -> Option<&str> {
        let inst = self.instances.get(instance.0 as usize)?;
        if let Some(key) = inst.binding(slot) {
            return Some(key);
        }
        self.parts[inst.part?.0 as usize].default_material(slot)
    }
}

/// Keys are non-empty and contain neither the path separator `/` nor the
/// placement separator `#`.
fn validate_key(key: &str) -> Result<(), AssemblyError> {
    if key.is_empty() || key.contains(['/', '#']) {
        Err(AssemblyError::InvalidKey(key.to_string()))
    } else {
        Ok(())
    }
}

fn finite_placement(placement: &Placement3) -> bool {
    placement.rows.iter().flatten().all(|v| v.is_finite())
}

#[cfg(test)]
mod tests {
    use super::*;
    use exedra_constructive::builders;
    use exedra_constructive::ir::{CapMode, Node, NodeKind, RecipeBuilder};

    fn test_recipe() -> Recipe {
        let mut b = RecipeBuilder::new();
        let front = b.material_slot("front");
        let body = b.material_slot("body");
        let profile = b.add_profile(builders::rect_from_corner(40.0, 20.0).unwrap());
        let _ = body;
        let node = b
            .add_node(
                Node::new(NodeKind::Extrude {
                    profile,
                    placement: Placement3::IDENTITY,
                    height: 10.0,
                    caps: CapMode::Both,
                })
                .with_material(front),
            )
            .unwrap();
        b.finish(node).unwrap()
    }

    fn single_slot_recipe() -> Recipe {
        let mut b = RecipeBuilder::new();
        let surface = b.material_slot("surface");
        let profile = b.add_profile(builders::rect_from_corner(40.0, 20.0).unwrap());
        let node = b
            .add_node(
                Node::new(NodeKind::Extrude {
                    profile,
                    placement: Placement3::IDENTITY,
                    height: 10.0,
                    caps: CapMode::Both,
                })
                .with_material(surface),
            )
            .unwrap();
        b.finish(node).unwrap()
    }

    #[test]
    fn part_registration_and_lookup() {
        let mut asm = Assembly::new();
        let part = asm.add_recipe_part("panel", test_recipe()).unwrap();
        assert_eq!(asm.part_by_key("panel"), Some(part));
        assert_eq!(asm.part(part).unwrap().slots(), &["front", "body"]);
        assert_eq!(asm.part(part).unwrap().default_slot(), None);
        assert_eq!(
            asm.add_recipe_part("panel", test_recipe()),
            Err(AssemblyError::DuplicatePartKey("panel".into()))
        );
        assert_eq!(
            asm.add_recipe_part("", test_recipe()),
            Err(AssemblyError::InvalidKey(String::new()))
        );
    }

    #[test]
    fn declaring_one_recipe_slot_does_not_assign_unrelated_geometry() {
        let mut asm = Assembly::new();
        let part = asm
            .add_recipe_part("single-slot", single_slot_recipe())
            .unwrap();
        let def = asm.part(part).unwrap();
        assert_eq!(def.default_slot(), None);
        assert_eq!(def.region_slot(42), None);
    }

    #[test]
    fn instance_tree_identity_round_trip() {
        let mut asm = Assembly::new();
        let part = asm.add_recipe_part("panel", test_recipe()).unwrap();
        let root = asm
            .add_instance(None, "frame", part, Placement3::IDENTITY)
            .unwrap();
        let crossbar = asm
            .add_instance(
                Some(root),
                "crossbar-1",
                part,
                Placement3::translate(0.0, 0.0, 5.0),
            )
            .unwrap();
        let path = asm.path_of(crossbar).unwrap();
        assert_eq!(path, InstancePath::from_segments(&["frame", "crossbar-1"]));
        assert_eq!(alloc::format!("{path}"), "frame/crossbar-1");
        assert_eq!(asm.resolve_path(&path), Some(crossbar));
        assert_eq!(
            asm.instances_with_ids()
                .map(|(id, instance)| (id, instance.key()))
                .collect::<Vec<_>>(),
            alloc::vec![(root, "frame"), (crossbar, "crossbar-1")]
        );
        assert_eq!(asm.instances_with_ids().len(), asm.instances().len());
        assert_eq!(
            asm.resolve_path(&InstancePath::from_segments(&["frame", "missing"])),
            None
        );
    }

    #[test]
    fn sibling_keys_unique_per_parent() {
        let mut asm = Assembly::new();
        let part = asm.add_recipe_part("panel", test_recipe()).unwrap();
        let root = asm
            .add_instance(None, "frame", part, Placement3::IDENTITY)
            .unwrap();
        asm.add_instance(Some(root), "panel", part, Placement3::IDENTITY)
            .unwrap();
        assert_eq!(
            asm.add_instance(Some(root), "panel", part, Placement3::IDENTITY),
            Err(AssemblyError::DuplicateChildKey {
                parent: Some(root),
                key: "panel".into()
            })
        );
        // Same key under a different parent is fine.
        let other = asm
            .add_instance(None, "island", part, Placement3::IDENTITY)
            .unwrap();
        assert!(
            asm.add_instance(Some(other), "panel", part, Placement3::IDENTITY)
                .is_ok()
        );
        // Separator and empty keys rejected.
        assert_eq!(
            asm.add_instance(None, "a/b", part, Placement3::IDENTITY),
            Err(AssemblyError::InvalidKey("a/b".into()))
        );
    }

    #[test]
    fn validation_errors_are_typed() {
        let mut asm = Assembly::new();
        let part = asm.add_recipe_part("panel", test_recipe()).unwrap();
        assert_eq!(
            asm.add_instance(None, "x", PartId(9), Placement3::IDENTITY),
            Err(AssemblyError::UnknownPart(PartId(9)))
        );
        assert_eq!(
            asm.add_instance(Some(InstanceId(3)), "x", part, Placement3::IDENTITY),
            Err(AssemblyError::UnknownInstance(InstanceId(3)))
        );
        let bad = Placement3 {
            rows: [[f64::NAN; 4]; 3],
        };
        assert_eq!(
            asm.add_instance(None, "x", part, bad),
            Err(AssemblyError::NonFinitePlacement)
        );
    }

    #[test]
    fn material_binding_resolves_with_inheritance() {
        let mut asm = Assembly::new();
        let part = asm.add_recipe_part("panel", test_recipe()).unwrap();
        asm.set_part_material(part, "front", "oak").unwrap();
        let a = asm
            .add_instance(None, "a", part, Placement3::IDENTITY)
            .unwrap();
        let b = asm
            .add_instance(None, "b", part, Placement3::IDENTITY)
            .unwrap();
        asm.bind_material(b, "front", "walnut").unwrap();
        let front = asm.part(part).unwrap().slot_index("front").unwrap();
        assert_eq!(asm.resolved_material(a, front), Some("oak"));
        assert_eq!(asm.resolved_material(b, front), Some("walnut"));
        // Rebinding replaces.
        asm.bind_material(b, "front", "ash").unwrap();
        assert_eq!(asm.resolved_material(b, front), Some("ash"));
        assert_eq!(
            asm.bind_material(b, "nope", "x"),
            Err(AssemblyError::UnknownSlot {
                part,
                slot: "nope".into()
            })
        );
    }

    #[test]
    fn region_slot_mapping_with_default() {
        let mut asm = Assembly::new();
        let part = asm.add_recipe_part("panel", test_recipe()).unwrap();
        asm.set_default_slot(part, "body").unwrap();
        asm.bind_region_slot(part, 0, "front").unwrap();
        let def = asm.part(part).unwrap();
        let front = def.slot_index("front").unwrap();
        let body = def.slot_index("body").unwrap();
        assert_eq!(def.region_slot(0), Some(front));
        assert_eq!(def.region_slot(7), Some(body));
    }

    #[test]
    fn binding_edits_do_not_bump_content_generation() {
        let mut asm = Assembly::new();
        let part = asm.add_recipe_part("panel", test_recipe()).unwrap();
        let a = asm
            .add_instance(None, "a", part, Placement3::IDENTITY)
            .unwrap();
        let generation = asm.content_generation();
        asm.bind_material(a, "front", "oak").unwrap();
        asm.set_metadata(a, "variant", "A-1").unwrap();
        assert_eq!(asm.content_generation(), generation);
        asm.replace_part_source(part, PartSource::Recipe(test_recipe()))
            .unwrap();
        assert!(asm.content_generation() > generation);
    }

    #[test]
    fn metadata_last_write_wins() {
        let mut asm = Assembly::new();
        let part = asm.add_recipe_part("panel", test_recipe()).unwrap();
        let a = asm
            .add_instance(None, "a", part, Placement3::IDENTITY)
            .unwrap();
        asm.set_metadata(a, "variant", "A-1").unwrap();
        asm.set_metadata(a, "note", "demo").unwrap();
        asm.set_metadata(a, "variant", "A-2").unwrap();
        assert_eq!(
            asm.instance(a).unwrap().metadata(),
            &[
                ("variant".into(), "A-2".into()),
                ("note".into(), "demo".into())
            ]
        );
    }
}
