// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use crate::{Document, ReadError};
use alloc::vec::Vec;
use exedra_mesh::{PositionIndexer, WeldError};

/// Explicit unit conversion and welding policy for [`Document::indexed`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct IndexOptions {
    /// Positive finite destination units per file unit. Defaults to one.
    pub scale: f64,
    /// Inclusive weld distance in destination units. Zero means exact equality.
    pub weld_tolerance: f32,
}

impl Default for IndexOptions {
    fn default() -> Self {
        Self {
            scale: 1.,
            weld_tolerance: 0.,
        }
    }
}

/// Source-order indexed triangles. A triangle may collapse during welding.
/// Indexing never discards, reorders or reverses it.
#[derive(Clone, Debug, PartialEq)]
pub struct IndexedMesh {
    /// Representative coordinates in first occurrence order.
    pub positions: Vec<[f32; 3]>,
    /// One triangle per source facet, with matching corner order.
    pub triangles: Vec<[u32; 3]>,
}

/// Failure converting an STL document to indexed triangles.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum IndexError {
    /// Invalid or nonpositive conversion factor.
    InvalidScale,
    /// Conversion overflowed a coordinate or rounded a nonzero value to zero.
    ScaleRange {
        /// Zero-based facet number.
        facet: usize,
        /// Source corner within the facet.
        corner: usize,
    },
    /// Malformed source data.
    Read(ReadError),
    /// Invalid tolerance or too many source corners.
    Weld(WeldError),
}

impl core::fmt::Display for IndexError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::InvalidScale => f.write_str("STL scale must be positive and finite"),
            Self::ScaleRange { facet, corner } => write!(
                f,
                "scaled coordinate out of range at facet {facet}, corner {corner}"
            ),
            Self::Read(e) => e.fmt(f),
            Self::Weld(e) => e.fmt(f),
        }
    }
}
impl core::error::Error for IndexError {}

impl Document<'_> {
    /// Decode directly into an indexed mesh for inspection or repair.
    ///
    /// Each component is scaled in `f64` and rounded to `f32` before
    /// indexing. Input normals and attributes remain available via the
    /// original document's [`Self::facets`] in the same order. This stores
    /// only representative positions, the weld lookup and output triangles.
    ///
    /// ```
    /// use exedra_io_stl::{Document, IndexOptions, Limits};
    /// use exedra_mesh::{indexed_mesh_facts, PartitionIndices};
    ///
    /// let bytes = b"solid plate\nfacet normal 0 0 1 outer loop
    ///     vertex 0 0 0 vertex 1000 0 0 vertex 0 1000 0
    ///     endloop endfacet\nendsolid plate";
    /// let doc = Document::parse(bytes, Limits::default())?;
    /// let mesh = doc.indexed(IndexOptions { scale: 0.001, ..IndexOptions::default() })?;
    /// let labels = PartitionIndices::Original(mesh.positions.len());
    /// let facts = indexed_mesh_facts(&mesh.triangles, labels)?;
    /// assert_eq!(mesh.positions[1], [1., 0., 0.]);
    /// assert!(!facts.has_closed_topology());
    /// # Ok::<(), Box<dyn std::error::Error>>(())
    /// ```
    ///
    /// # Errors
    /// Refuses malformed input, invalid options, unrepresentable scales or
    /// more than `u32::MAX` input corners. No partial result is returned.
    pub fn indexed(&self, options: IndexOptions) -> Result<IndexedMesh, IndexError> {
        if !options.scale.is_finite() || options.scale <= 0. {
            return Err(IndexError::InvalidScale);
        }
        let mut points = PositionIndexer::new(options.weld_tolerance).map_err(IndexError::Weld)?;
        let count = self.declared_facets().unwrap_or(0);
        if count > u32::MAX as usize / 3 {
            return Err(IndexError::Weld(WeldError::TooManyPositions {
                count: count.saturating_mul(3),
            }));
        }
        let mut triangles = Vec::with_capacity(count);
        for (facet, item) in self.facets().enumerate() {
            let mut triangle = [0; 3];
            for (corner, mut point) in item
                .map_err(IndexError::Read)?
                .vertices
                .into_iter()
                .enumerate()
            {
                if options.scale != 1. {
                    for component in &mut point {
                        #[expect(
                            clippy::cast_possible_truncation,
                            reason = "checked narrowing to mesh coordinates"
                        )]
                        let x = (f64::from(*component) * options.scale) as f32;
                        if !x.is_finite() || (x == 0. && *component != 0.) {
                            return Err(IndexError::ScaleRange { facet, corner });
                        }
                        *component = x;
                    }
                }
                triangle[corner] = points.insert(point).map_err(IndexError::Weld)?;
            }
            triangles.push(triangle);
        }
        Ok(IndexedMesh {
            positions: points.into_positions(),
            triangles,
        })
    }
}
