// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Optional native scenes over independently usable Exedra construction.
//!
//! `LayerStack` owns authored scene structure, composition, overrides and undo.
//! Exedra owns geometry intent; `exedra_compile` owns compilation, extraction,
//! retained queries and cache lifetimes.
//! This crate lowers typed scene inputs through a caller-owned shared compiler
//! and publishes conventional polygon meshes without an `Assembly` or a second
//! scene tree. The geometry crates have no dependency on this integration.
//!
//! The initial authored vocabulary is [`BOX_SCHEMA`] and [`CYLINDER_SCHEMA`],
//! both derived from USD `GenerativeProcedural`. [`SceneEvaluator::sync`] samples
//! tracked composed parameters and publishes through a caller-selected edit
//! target, preserving partner opinions. Transforms and material bindings remain
//! native stage data; changing them reuses local geometry. Returned snapshots
//! retain topology, source maps, extraction buffers and reports, plus the
//! recipe for recipe-backed sources.
//!
//! Hosts add their own procedural schemas with
//! [`SceneEvaluator::register_generator`], which may return recipe, native
//! analytic or baked sources. [`native`] stores exact native boundary bodies as
//! a versioned archive on ordinary prims and restores them.
//!
//! This is an initial scene-authoring surface, not a complete recipe schema or
//! asset importer. Direct callers continue using `Recipe`, `evaluate`, part
//! compilation and extraction without loading a scene implementation.

#![cfg_attr(docsrs, feature(doc_cfg))]
#![no_std]
extern crate alloc;

mod error;
mod generator;
mod geometry;
/// Exact native-body archives and caller-owned stage persistence.
pub mod native;
mod primitive;
mod runtime;

pub use error::{SceneError, SceneErrorKind};
pub use generator::{GeneratorIdentity, GeneratorRegistration, GeneratorRegistrationError};
pub use primitive::{
    BOX_SCHEMA, CYLINDER_SCHEMA, HEIGHT, RADIUS, SEGMENTS, SIZE, define_primitive, register_schemas,
};
pub use runtime::{GENERATED_CHILD, SceneEvaluator, SceneSnapshot, SourceGeometry, SyncStats};

/// Uniform native face IDs, one per published polygon, for retained native inputs.
/// IDs are local to `SourceGeometry::native` and its source installation.
/// Partners replacing generated topology must maintain their own correspondence;
/// this manifest describes the producer's retained output, not arbitrary overrides.
pub const NATIVE_FACE: &str = "primvars:exedra:nativeFace";

/// Scene-independent compiler, geometry inputs and retained query snapshots.
pub use exedra_compile as compile;

/// Native layers, composition, paths, transactions and change reports.
pub use layerstack as composition;
pub use layerstack::{LiveStage, Stage};
/// Native geometry, procedural and shading schemas, views, edit handles and queries.
pub use layerstack_schemas as schemas;
pub use layerstack_schemas::{Scene, Time};

#[cfg(test)]
mod tests;
