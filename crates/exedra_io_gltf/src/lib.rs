// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! glTF 2.0 exchange. Enable `read` to inspect GLB containers and `write`
//! to export compiled geometry. Both are enabled by default.

#![cfg_attr(docsrs, feature(doc_cfg))]
#![cfg_attr(all(feature = "read", feature = "write"), doc = include_str!("../README.md"))]

#[cfg(any(feature = "read", feature = "write"))]
mod error;
#[cfg(any(feature = "read", feature = "write"))]
pub use error::GltfError;

#[cfg(feature = "read")]
mod inspect;
#[cfg(feature = "read")]
pub use inspect::GlbDocument;

#[cfg(feature = "write")]
mod write;
#[cfg(feature = "write")]
pub use write::*;
