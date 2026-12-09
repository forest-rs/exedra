// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

#![doc = include_str!("../README.md")]

mod prepare;
#[cfg(test)]
mod tests;

use std::fmt;

use exedra_mesh::{AttributeStream, TriMesh, TriMeshGeometryError};
use prepare::WorkingMesh;

/// Controls one independent display level of detail.
#[derive(Clone, Debug)]
pub struct LodOptions<'a> {
    /// Desired maximum number of triangles. Zero requests the smallest permitted mesh.
    pub target_triangles: usize,
    /// Maximum meshoptimizer error, relative to the longest side of the mesh bounds.
    /// The estimate includes primary normal and UV distortion. Defaults to no practical limit.
    pub max_error: f32,
    /// Keep open render edges and coincident split render vertices fixed. Defaults to true.
    pub lock_boundaries: bool,
    /// Render vertices to retain, including coincident copies. Each must be referenced.
    pub locked_vertices: &'a [u32],
    /// Optional material or picking ID per input triangle, in index-buffer order.
    /// Region boundaries stay fixed even when `lock_boundaries` is false.
    pub triangle_regions: Option<&'a [u32]>,
}

impl LodOptions<'_> {
    /// Requests a triangle budget with open edges and render seams protected.
    #[must_use]
    pub const fn new(target_triangles: usize) -> Self {
        Self {
            target_triangles,
            max_error: f32::MAX,
            lock_boundaries: true,
            locked_vertices: &[],
            triangle_regions: None,
        }
    }
}

/// Compact geometry and correspondence for one display LOD.
#[derive(Clone, Debug, PartialEq)]
pub struct DisplayLod {
    /// Triangle mesh with only referenced render vertices, in first-use order.
    pub mesh: TriMesh,
    /// Input render-vertex index for each output vertex.
    pub source_vertices: Vec<u32>,
    /// Region of each output triangle, present when input regions were supplied.
    pub triangle_regions: Option<Vec<u32>>,
    /// Achieved reduction and error estimate.
    pub report: LodReport,
}

/// Measured outcome of a simplification request.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LodReport {
    /// Original triangle count.
    pub input_triangles: usize,
    /// Requested triangle budget.
    pub target_triangles: usize,
    /// Triangle count in the returned mesh.
    pub output_triangles: usize,
    /// Meshoptimizer's relative error estimate for the returned geometry.
    pub estimated_error: f32,
    /// True when a candidate lost a protected vertex, edge or region and the input was retained.
    pub kept_input_for_features: bool,
}

impl LodReport {
    /// Returns whether the output fits the requested budget.
    #[must_use]
    pub const fn target_reached(&self) -> bool {
        self.output_triangles <= self.target_triangles
    }
}

/// Input validation or simplification failure.
#[derive(Clone, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum LodError {
    /// Input positions or indices failed geometry validation.
    InputGeometry(TriMeshGeometryError),
    /// Simplification produced degenerate geometry.
    OutputGeometry(TriMeshGeometryError),
    /// A vertex stream or triangle region list has the wrong number of entries.
    Length {
        /// Stream or list name.
        stream: &'static str,
        /// Required number of entries.
        expected: usize,
        /// Supplied number of entries.
        actual: usize,
    },
    /// A normal or UV used in the error metric contains NaN or infinity.
    NonFiniteAttribute {
        /// Attribute name.
        stream: &'static str,
        /// Input render vertex.
        vertex: usize,
    },
    /// A requested lock has no incident input triangle.
    UnreferencedLock(u32),
    /// The error limit must be finite and nonnegative.
    InvalidErrorLimit,
    /// The input exceeds the native simplifier's index range.
    TooLarge,
    /// The native simplifier cannot represent the coordinate extent or error estimate.
    NumericRange,
}

impl fmt::Display for LodError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InputGeometry(e) => write!(f, "invalid source mesh: {e}"),
            Self::OutputGeometry(e) => write!(f, "invalid simplified mesh: {e}"),
            Self::Length {
                stream,
                expected,
                actual,
            } => write!(f, "{stream} has {actual} entries, expected {expected}"),
            Self::NonFiniteAttribute { stream, vertex } => {
                write!(f, "{stream} at render vertex {vertex} is nonfinite")
            }
            Self::UnreferencedLock(v) => write!(f, "locked vertex {v} has no incident triangle"),
            Self::InvalidErrorLimit => {
                f.write_str("the error limit must be finite and nonnegative")
            }
            Self::TooLarge => f.write_str("mesh exceeds the simplifier's index range"),
            Self::NumericRange => f.write_str("mesh exceeds the simplifier's numeric range"),
        }
    }
}

impl std::error::Error for LodError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::InputGeometry(e) | Self::OutputGeometry(e) => Some(e),
            _ => None,
        }
    }
}

/// Builds one compact display LOD. Each normal component has weight 1 and
/// each primary UV component has weight 1 in meshoptimizer's error metric.
/// Tangents and extra attributes follow their surviving source vertices.
///
/// Topology, feature locks and the error limit can leave the result above budget.
/// A budget at or above the input count only compacts the buffers.
///
/// # Errors
///
/// Returns a [`LodError`] for malformed input, unsupported numeric ranges or
/// invalid output geometry. Optional built-in streams may be empty. Every
/// supplied extra stream must have one entry per input position.
pub fn simplify(mesh: &TriMesh, options: &LodOptions<'_>) -> Result<DisplayLod, LodError> {
    validate(mesh, options)?;
    let input_triangles = mesh.indices.len() / 3;
    let mut report = LodReport {
        input_triangles,
        target_triangles: options.target_triangles,
        output_triangles: input_triangles,
        estimated_error: 0.0,
        kept_input_for_features: false,
    };
    if options.target_triangles < input_triangles {
        let working = WorkingMesh::new(mesh, options);
        let (mut indices, error) = working.reduce(mesh, options)?;
        if working.preserves_features(&indices) {
            let triangle_regions = options.triangle_regions.map(|_| {
                indices
                    .as_chunks::<3>()
                    .0
                    .iter()
                    .map(|t| working.region(t[0]))
                    .collect()
            });
            for v in &mut indices {
                *v = working.source(*v);
            }
            let (mesh, source_vertices) = compact(mesh, &indices);
            mesh.validate_geometry().map_err(LodError::OutputGeometry)?;
            report.output_triangles = indices.len() / 3;
            report.estimated_error = error;
            return Ok(DisplayLod {
                mesh,
                source_vertices,
                triangle_regions,
                report,
            });
        }
        report.kept_input_for_features = true;
    }
    let (mesh, source_vertices) = compact(mesh, &mesh.indices);
    Ok(DisplayLod {
        mesh,
        source_vertices,
        triangle_regions: options.triangle_regions.map(<[u32]>::to_vec),
        report,
    })
}

fn validate(mesh: &TriMesh, options: &LodOptions<'_>) -> Result<(), LodError> {
    if !options.max_error.is_finite() || options.max_error < 0.0 {
        return Err(LodError::InvalidErrorLimit);
    }
    if u32::try_from(mesh.indices.len()).is_err() || u32::try_from(mesh.positions.len()).is_err() {
        return Err(LodError::TooLarge);
    }
    mesh.validate_geometry().map_err(LodError::InputGeometry)?;
    fn length(stream: &'static str, actual: usize, expected: usize) -> Result<(), LodError> {
        if actual == expected {
            Ok(())
        } else {
            Err(LodError::Length {
                stream,
                expected,
                actual,
            })
        }
    }
    for (stream, actual) in [
        ("normals", mesh.normals.len()),
        ("UVs", mesh.uvs.len()),
        ("tangents", mesh.tangents.len()),
    ] {
        if actual != 0 {
            length(stream, actual, mesh.positions.len())?;
        }
    }
    for attr in &mesh.attributes {
        length(attr.name, attr.values.len(), mesh.positions.len())?;
    }
    if let Some(regions) = options.triangle_regions {
        length("triangle regions", regions.len(), mesh.indices.len() / 3)?;
    }
    fn finite<const N: usize>(stream: &'static str, values: &[[f32; N]]) -> Result<(), LodError> {
        if let Some(vertex) = values.iter().position(|v| v.iter().any(|x| !x.is_finite())) {
            return Err(LodError::NonFiniteAttribute { stream, vertex });
        }
        Ok(())
    }
    finite("normals", &mesh.normals)?;
    finite("UVs", &mesh.uvs)?;
    if !options.locked_vertices.is_empty() {
        let mut referenced = vec![false; mesh.positions.len()];
        for &v in &mesh.indices {
            referenced[v as usize] = true;
        }
        for &v in options.locked_vertices {
            if referenced.get(v as usize) != Some(&true) {
                return Err(LodError::UnreferencedLock(v));
            }
        }
    }
    Ok(())
}

fn compact(mesh: &TriMesh, indices: &[u32]) -> (TriMesh, Vec<u32>) {
    let mut remap = vec![u32::MAX; mesh.positions.len()];
    let mut sources = Vec::new();
    let indices = indices
        .iter()
        .map(|&v| {
            let index = &mut remap[v as usize];
            if *index == u32::MAX {
                *index = u32::try_from(sources.len()).expect("validated vertex count");
                sources.push(v);
            }
            *index
        })
        .collect();
    fn gather<T: Copy>(values: &[T], sources: &[u32]) -> Vec<T> {
        if values.is_empty() {
            return Vec::new();
        }
        sources.iter().map(|&v| values[v as usize]).collect()
    }
    let compact = TriMesh {
        indices,
        positions: gather(&mesh.positions, &sources),
        uvs: gather(&mesh.uvs, &sources),
        normals: gather(&mesh.normals, &sources),
        tangents: gather(&mesh.tangents, &sources),
        attributes: mesh
            .attributes
            .iter()
            .map(|a| AttributeStream {
                domain: a.domain,
                name: a.name,
                values: a.values.gather(&sources),
            })
            .collect(),
    };
    (compact, sources)
}
