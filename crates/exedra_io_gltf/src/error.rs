// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

#[cfg(feature = "write")]
use exedra_compile::CompilationMismatch;
#[cfg(feature = "write")]
use exedra_constructive::evaluate::GeometryReport;

/// A failure inspecting or exporting glTF.
#[derive(Clone, Debug, PartialEq)]
#[non_exhaustive]
pub enum GltfError {
    /// A referenced caller-local texture index has no resource.
    #[cfg(feature = "write")]
    MissingTexture {
        /// Index supplied by the material resolver's texture reference.
        index: u32,
    },
    /// A texture resource has an invalid encoding signature or sampler field.
    #[cfg(feature = "write")]
    InvalidTexture {
        /// Caller-local texture index.
        index: u32,
        /// Rejected resource field.
        field: &'static str,
    },
    /// A texture samples `TEXCOORD_0`, but its region contains missing or
    /// non-finite authored UVs.
    #[cfg(feature = "write")]
    MissingTextureCoordinates {
        /// Bound material key.
        material: String,
        /// Compilation-local part.
        part: u32,
        /// Body within the part.
        body: usize,
        /// Geometric region within the body.
        region: u32,
    },
    /// A material's texture samples `TEXCOORD_n` (`n >= 1`), but the
    /// primitive's geometry exports no such attribute.
    #[cfg(feature = "write")]
    MissingTextureCoordinateSet {
        /// Bound material key.
        material: String,
        /// The texture reference, for example `"normalTexture"`.
        texture: &'static str,
        /// The UV set the texture samples.
        set: u32,
        /// Compilation-local part.
        part: u32,
        /// Body within the part.
        body: usize,
        /// Geometric region within the body.
        region: u32,
    },
    /// A bound material key has no description in the supplied resolver.
    #[cfg(feature = "write")]
    MissingMaterial {
        /// The unresolved caller material key.
        key: String,
    },
    /// A resolved material has an invalid object, field type, or factor value.
    #[cfg(feature = "write")]
    InvalidMaterial {
        /// The caller material key.
        key: String,
        /// The invalid glTF material field.
        field: String,
    },
    /// A material requests a field outside the supported export subset.
    #[cfg(feature = "write")]
    UnsupportedMaterialField {
        /// The caller material key.
        key: String,
        /// The unsupported glTF material field.
        field: String,
    },
    /// The supplied compilation does not match the export records' captured geometry.
    #[cfg(feature = "write")]
    CompilationMismatch(CompilationMismatch),
    /// An export record violates hierarchy, geometry or attribute correspondence.
    #[cfg(feature = "write")]
    InvalidInput {
        /// Precise input field or geometry handle.
        path: String,
        /// Checked invariant that failed.
        reason: &'static str,
    },
    /// An exported part retains error-level diagnostics from a partial evaluation.
    ///
    /// Compiled inputs the export does not emit are not checked.
    #[cfg(feature = "write")]
    IncompleteGeometry {
        /// Compilation-local part with the error-level report.
        part: u32,
        /// Complete evaluation evidence, retained independently of the snapshot.
        report: Box<GeometryReport>,
    },
    /// An attribute mapping is not valid glTF: `TEXCOORD_0` (the primary UV
    /// set), a custom name without a leading `_`, a repeated semantic, or an
    /// indexed set whose lower sets are not mapped (`TEXCOORD` sets must be
    /// `1..=k`, `COLOR` sets `0..=k`).
    #[cfg(feature = "write")]
    InvalidAttributeMapping {
        /// The mapped stream.
        stream: &'static str,
        /// The rejected semantic.
        semantic: String,
        /// Why the mapping was rejected.
        reason: &'static str,
    },
    /// A body lacks the stream of an indexed set while a higher set of the
    /// same semantic is present, so exporting it would leave a gap glTF
    /// forbids. A missing highest set is skipped and counted instead.
    #[cfg(feature = "write")]
    AttributeSetGap {
        /// The missing stream.
        stream: &'static str,
        /// The semantic it maps to.
        semantic: String,
        /// Compilation-local part.
        part: u32,
        /// Body within the part.
        body: usize,
    },
    /// A mapped stream's value type does not fit its semantic, for example a
    /// `u32` stream mapped to `COLOR_0`.
    #[cfg(feature = "write")]
    AttributeTypeMismatch {
        /// The mapped stream.
        stream: &'static str,
        /// The target semantic.
        semantic: String,
        /// Compilation-local part.
        part: u32,
        /// Body within the part.
        body: usize,
    },
    /// A `u32` stream holds a value its [`crate::IntegerEncoding`] cannot represent
    /// exactly.
    #[cfg(feature = "write")]
    UnrepresentableAttribute {
        /// The mapped stream.
        stream: &'static str,
        /// The target semantic.
        semantic: String,
        /// Compilation-local part.
        part: u32,
        /// Body within the part.
        body: usize,
        /// The first value out of range.
        value: u32,
    },
    /// The finished GLB would exceed its unsigned 32-bit container length.
    #[cfg(feature = "write")]
    GlbTooLarge,
    /// A GLB container header or chunk layout is invalid.
    #[cfg(feature = "read")]
    InvalidGlb {
        /// Stable explanation of the rejected container invariant.
        reason: &'static str,
    },
    /// The GLB JSON chunk is not valid JSON.
    #[cfg(feature = "read")]
    InvalidGlbJson {
        /// Parser detail suitable for diagnostics and test failures.
        message: String,
    },
}

impl std::fmt::Display for GltfError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            #[cfg(feature = "write")]
            Self::MissingTexture { index } => write!(f, "no texture resource for index {index}"),
            #[cfg(feature = "write")]
            Self::InvalidTexture { index, field } => {
                write!(f, "texture {index} has invalid field {field:?}")
            }
            #[cfg(feature = "write")]
            Self::MissingTextureCoordinates {
                material,
                part,
                body,
                region,
            } => write!(
                f,
                "material {material:?} requires authored UVs in part {part}, body {body}, region {region}"
            ),
            #[cfg(feature = "write")]
            Self::MissingTextureCoordinateSet {
                material,
                texture,
                set,
                part,
                body,
                region,
            } => write!(
                f,
                "material {material:?} {texture} samples TEXCOORD_{set}, which part {part}, body {body}, region {region} does not export"
            ),
            #[cfg(feature = "write")]
            Self::MissingMaterial { key } => write!(f, "no material description for {key:?}"),
            #[cfg(feature = "write")]
            Self::InvalidMaterial { key, field } => {
                write!(f, "material {key:?} has invalid field {field:?}")
            }
            #[cfg(feature = "write")]
            Self::UnsupportedMaterialField { key, field } => {
                write!(f, "material {key:?} requests unsupported field {field:?}")
            }
            #[cfg(feature = "write")]
            Self::CompilationMismatch(error) => error.fmt(f),
            #[cfg(feature = "write")]
            Self::InvalidInput { path, reason } => {
                write!(f, "invalid export input {path}: {reason}")
            }
            #[cfg(feature = "write")]
            Self::IncompleteGeometry { part, .. } => write!(
                f,
                "compiled part {part} has error-level geometry diagnostics"
            ),
            #[cfg(feature = "write")]
            Self::InvalidAttributeMapping {
                stream,
                semantic,
                reason,
            } => write!(f, "stream {stream:?} cannot map to {semantic}: {reason}"),
            #[cfg(feature = "write")]
            Self::AttributeSetGap {
                stream,
                semantic,
                part,
                body,
            } => write!(
                f,
                "part {part}, body {body} lacks stream {stream:?} for {semantic} below a higher set"
            ),
            #[cfg(feature = "write")]
            Self::AttributeTypeMismatch {
                stream,
                semantic,
                part,
                body,
            } => write!(
                f,
                "stream {stream:?} in part {part}, body {body} has the wrong type for {semantic}"
            ),
            #[cfg(feature = "write")]
            Self::UnrepresentableAttribute {
                stream,
                semantic,
                part,
                body,
                value,
            } => write!(
                f,
                "stream {stream:?} in part {part}, body {body} holds {value}, which {semantic} cannot represent exactly"
            ),
            #[cfg(feature = "write")]
            Self::GlbTooLarge => f.write_str("GLB output exceeds the 32-bit container limit"),
            #[cfg(feature = "read")]
            Self::InvalidGlb { reason } => write!(f, "invalid GLB container: {reason}"),
            #[cfg(feature = "read")]
            Self::InvalidGlbJson { message } => write!(f, "invalid GLB JSON chunk: {message}"),
        }
    }
}

impl std::error::Error for GltfError {
    #[cfg(feature = "write")]
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::CompilationMismatch(error) => Some(error),
            _ => None,
        }
    }
}
