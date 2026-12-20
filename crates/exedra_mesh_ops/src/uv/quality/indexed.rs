// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::{UvQualityIssue, UvTriangleMetrics, measure};

/// Failure to measure one triangle from independently indexed tables.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum IndexedUvError {
    /// At least one texture dimension was zero.
    EmptyTexture,
    /// A corner references a missing position.
    Position {
        /// Offset in the supplied triangle.
        corner: usize,
        /// Original index, including its sign.
        index: i64,
    },
    /// A corner references a missing texture coordinate.
    Uv {
        /// Offset in the supplied triangle.
        corner: usize,
        /// Original index, including its sign.
        index: i64,
    },
    /// The referenced values do not define a measurable map.
    Measurement(UvQualityIssue),
}

impl core::fmt::Display for IndexedUvError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::EmptyTexture => f.write_str("texture dimensions must be positive"),
            Self::Position { corner, index } => {
                write!(f, "corner {corner} references missing position {index}")
            }
            Self::Uv { corner, index } => {
                write!(f, "corner {corner} references missing UV {index}")
            }
            Self::Measurement(issue) => write!(f, "cannot measure triangle UVs: {issue:?}"),
        }
    }
}

impl core::error::Error for IndexedUvError {}

impl UvTriangleMetrics {
    /// Measure one triangle without constructing a mesh or expanding UV seams.
    ///
    /// Supply the three position rows and three UV rows in the same corner
    /// order. Both tables can use independent signed or unsigned indices.
    /// For vertex UVs pass the position rows twice. Use `[1, 1]` to measure
    /// UV repeats per position unit. Only referenced values are inspected.
    ///
    /// When inspecting a reduced mesh, gather UV indices by original corner,
    /// even when a corner came from a triangle that no longer exists.
    ///
    /// ```
    /// use exedra_mesh_ops::uv::quality::UvTriangleMetrics;
    /// let points = [[0.,0.,0.], [1.,0.,0.], [0.,1.,0.]];
    /// let uv = [[0.,0.], [1.,0.], [0.,1.], [0.,0.]];
    /// let m = UvTriangleMetrics::from_indexed(
    ///     &points, [0_u32,1,2], &uv, [3_i32,2,1], [1024,512],
    /// )?;
    /// assert!(m.mirrored);
    /// assert_eq!(m.anisotropy, 2.0);
    /// # Ok::<(), Box<dyn core::error::Error>>(())
    /// ```
    ///
    /// # Errors
    ///
    /// Checks the texture dimensions, then each corner's position and UV
    /// indices, then the same measurement conditions as [`super::visit_uv_quality`].
    pub fn from_indexed(
        positions: &[[f32; 3]],
        vertices: [impl Into<i64>; 3],
        uvs: &[[f32; 2]],
        uv_indices: [impl Into<i64>; 3],
        texture_size: [u32; 2],
    ) -> Result<Self, IndexedUvError> {
        if texture_size.contains(&0) {
            return Err(IndexedUvError::EmptyTexture);
        }
        let mut p = [[0.; 3]; 3];
        let mut uv = [[0.; 2]; 3];
        for (corner, (v, t)) in vertices.into_iter().zip(uv_indices).enumerate() {
            let index = v.into();
            p[corner] = usize::try_from(index)
                .ok()
                .and_then(|i| positions.get(i))
                .copied()
                .ok_or(IndexedUvError::Position { corner, index })?;
            let index = t.into();
            uv[corner] = usize::try_from(index)
                .ok()
                .and_then(|i| uvs.get(i))
                .copied()
                .ok_or(IndexedUvError::Uv { corner, index })?;
        }
        measure(p, uv, texture_size).map_err(IndexedUvError::Measurement)
    }
}
