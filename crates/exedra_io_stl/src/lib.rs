// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

#![no_std]
#![doc = include_str!("../README.md")]

#[cfg(all(feature = "read", feature = "mesh"))]
extern crate alloc;

#[cfg(all(feature = "read", feature = "mesh"))]
mod indexed;
#[cfg(all(feature = "read", feature = "mesh"))]
pub use indexed::{IndexError, IndexOptions, IndexedMesh};
#[cfg(all(feature = "write", feature = "mesh"))]
pub use write::{write_ascii_indexed, write_binary_indexed};

#[cfg(feature = "read")]
mod read;
#[cfg(feature = "read")]
pub use read::{Document, Limits, ReadError, ReadProblem};

#[cfg(feature = "write")]
mod write;
#[cfg(feature = "write")]
pub use exedra_io::WriteError;
#[cfg(feature = "write")]
pub use write::{EncodeError, write_ascii, write_binary};

/// One triangle in source order. The declared normal can disagree with the winding.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Facet {
    /// Declared facet normal, without normalization.
    pub normal: [f32; 3],
    /// Three corners in file units.
    pub vertices: [[f32; 3]; 3],
    /// Raw binary attribute word. No vendor-specific interpretation.
    pub attribute: u16,
}

#[cfg(any(feature = "read", feature = "write"))]
const PREFIX: usize = 84;
#[cfg(any(feature = "read", feature = "write"))]
const RECORD: usize = 50;

#[cfg(all(test, feature = "read", feature = "write"))]
mod tests;
