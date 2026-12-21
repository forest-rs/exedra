// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Structure head: part definitions, instance trees, and material binding
//! over Exedra geometry.
//!
//! This crate owns *cross-part structure*: registering part definitions
//! (constructive recipes, native models or baked meshes), arranging instances of them in
//! a tree under stable frontend-supplied keys, binding material slots to
//! opaque material keys, and flattening the result into an explicit render
//! list. It compiles parts once per distinct content and shares the result
//! across instances.
//!
//! Geometry compilation, caches, extraction and query snapshots are owned by
//! `exedra_compile`. This crate adapts its part records to that service and adds
//! captured placement and material binding. Standalone geometry callers can use
//! the service directly without registering parts or creating an instance tree.
//!
//! It intentionally does not own: geometry math (that is [`exedra_mesh`] and
//! [`exedra_constructive`]), parameter models, conditional logic, or
//! pricing — those belong to the external runtimes that drive this crate —
//! nor rendering itself, which consumes compiled buffers and instance poses.
//!
//! ## Identity
//!
//! Every instance is addressed by an instance path: the sequence of
//! frontend-supplied string keys from the assembly root down to the
//! instance. Paths are the *stable identity contract*: the same path across
//! re-evaluations denotes the same logical part, regardless of insertion
//! order, sibling count, or geometry changes. Indices are never identity.
//!
//! ## Typical flow
//!
//! Register each distinct part once, place it any number of times, compile
//! part-local geometry, then read the retained instance tree or flatten it for
//! drawables with placed bounds (conservative boxes by default, exact on
//! request through [`BoundsPolicy`]):
//!
//! ```
//! use exedra_assembly::{Assembly, ClearanceLimits, CompilePolicy, PartCompiler, ClearanceIndex, SurfaceClearanceLimits};
//! use exedra_constructive::{
//!     ir::{NodeKind, Placement3, PrimitiveSpec, RecipeBuilder},
//! };
//!
//! let mut builder = RecipeBuilder::new();
//! let root = builder
//!     .add_node(NodeKind::Primitive {
//!         spec: PrimitiveSpec::Box { size: [1.0; 3] },
//!         placement: Placement3::IDENTITY,
//!     })
//!     .expect("valid box");
//! let recipe = builder.finish(root).expect("valid recipe");
//!
//! let mut assembly = Assembly::new();
//! let part = assembly.add_recipe_part("box", recipe).expect("unique part key");
//! assembly
//!     .add_instance(None, "left", part, Placement3::IDENTITY)
//!     .expect("unique root key");
//! assembly
//!     .add_instance(None, "right", part, Placement3::translate(2.0, 0.0, 0.0))
//!     .expect("unique root key");
//!
//! let snapshot = PartCompiler::new()
//!     .compile_snapshot(&assembly, &CompilePolicy::default())
//!     .expect("part compiles");
//! let render_list = snapshot.render();
//!
//! assert_eq!(snapshot.compiled().part(part).unwrap().triangle_count(), 12);
//! assert_eq!(render_list.triangle_count(), 24);
//!
//! let survey = snapshot.inspect_winding(100);
//! assert_eq!(survey.bodies().len(), 1);
//! assert_eq!(survey.bodies().next().unwrap().faces_to_reverse().unwrap().len(), 0);
//! assert!(survey.placements().all(|p| p.reflected == Some(false)));
//!
//! let limits = ClearanceLimits {
//!     max_placed_bodies: 100,
//!     max_pair_tests: 500,
//!     max_candidates: 50,
//! };
//! let report = render_list.clearance_candidates(1.0, limits).unwrap();
//! assert_eq!(report.candidates.len(), 1);
//! let pair = report.candidates[0];
//! assert_eq!(pair.first.to_string(), "left");
//! assert_eq!(pair.second.to_string(), "right");
//! assert_eq!(pair.distance_lower_bound, 1.0);
//!
//! // Preview moving just the right box and measure the new surface gap.
//! let mut index = ClearanceIndex::new(&snapshot).unwrap();
//! index.set_world(pair.second, Placement3::translate(1.25, 0., 0.)).unwrap();
//! let measured = index.query(Some(pair.second), 0.5, SurfaceClearanceLimits {
//!     max_box_tests: 100, max_triangle_pairs: 144, max_hits: 1,
//! }).unwrap();
//! assert_eq!(measured.hits[0].distance, 0.25);
//! assert_eq!(measured.hits[0].first.part, part);
//! ```

#![cfg_attr(docsrs, feature(doc_cfg))]
#![no_std]
extern crate alloc;
#[cfg(feature = "std")]
extern crate std;

pub mod assembly;
pub mod clearance;
pub mod compile;
pub mod flatten;
pub mod interchange;
pub mod pattern;
mod winding;
pub use winding::{BodyWinding, PlacedWinding, WindingSurvey};

pub use assembly::{
    AppendMap, Assembly, AssemblyError, IndexedAssembly, Instance, InstanceId, InstancePath,
    LodLevel, Occurrence, PartDef, PartId, PartSource, PlacedPart, PlacementPath, PlacementSet,
    PlacementSetId, SlotIndex,
};
pub use clearance::*;
pub use compile::assembly_fingerprint;
pub use compile::{
    BodyLookupError, CompilationMismatch, CompileCounters, CompileError, CompilePolicy,
    CompiledBody, CompiledPart, CompiledParts, EvaluationSnapshot, PartCompiler, PartFingerprint,
    PolicyFingerprint, RegionRange, SignedVolume, SnapshotBody, SnapshotSurfaceInventory,
    SnapshotWorkplane, StaleSelection, VolumeError,
};
pub use exedra_mesh::NormalsSource;
pub use exedra_mesh_ops::measure::{ShellError, ShellOrientation};
pub use flatten::{
    BoundsPolicy, FlattenOptions, LodEmission, LodTag, RenderBatch, RenderItem, RenderList,
    ResolvedRegion, flatten, flatten_with,
};

/// Narrows a validated count to `u32`.
///
/// Callers guarantee the `u32` budget structurally (validated collections).
pub(crate) fn len_u32(n: usize) -> u32 {
    debug_assert!(u32::try_from(n).is_ok(), "count budget validated upstream");
    #[expect(
        clippy::cast_possible_truncation,
        reason = "collection sizes are validated against the u32 budget at construction"
    )]
    {
        n as u32
    }
}

/// Optional adapter from standalone assembly structure to glTF export records.
#[cfg(feature = "gltf")]
pub mod gltf;
