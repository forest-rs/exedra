// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::{
    UvFaceMapping, UvInput, UvMappingError, UvMappingParams, UvMappingScratch, UvOutput,
    UvProjection, UvScope, UvSet, include_bounds,
};
use alloc::vec::Vec;
use exedra_mesh::{
    IndexedPolygons, PolygonAttribute, PolygonRenderError, PolygonStream, SourceCorner,
};
use hashbrown::HashMap;

/// Borrowed channels in the original polygon domains. A missing channel
/// has no authored values. Only the target, the source for existing UVs,
/// and normal overrides for box projection are read.
#[derive(Clone, Copy, Debug, Default)]
pub struct IndexedUvChannels<'a, I> {
    /// First texture coordinate set.
    pub primary: Option<PolygonAttribute<'a, I, 2>>,
    /// Second texture coordinate set.
    pub secondary: Option<PolygonAttribute<'a, I, 2>>,
    /// Optional box projection normal overrides. Missing rows use the geometric normal.
    pub normals: Option<PolygonAttribute<'a, I, 3>>,
    /// Explicit missing row in independently indexed streams, e.g. `-1`.
    /// Choose an index outside the input and output value ranges. Without
    /// this option every invalid row is an error.
    pub missing_index: Option<I>,
}

impl<'a, I: Copy> IndexedUvChannels<'a, I> {
    fn get(&self, set: UvSet) -> Option<PolygonAttribute<'a, I, 2>> {
        match set {
            UvSet::Primary => self.primary,
            UvSet::Secondary => self.secondary,
        }
    }
}

fn stream(set: UvSet) -> PolygonStream {
    match set {
        UvSet::Primary => PolygonStream::Uv,
        UvSet::Secondary => PolygonStream::ExtraUv(set.key().name()),
    }
}

/// A mapping refusal before any changes to the caller's attributes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum IndexedUvMappingError {
    /// Selected face offset outside the original face buffer.
    InvalidFace(usize),
    /// Invalid domain length or attribute index.
    Attribute(PolygonRenderError),
    /// Invalid parameters or an invalid input at an original corner.
    Mapping {
        /// Absent for invalid parameters.
        source: Option<SourceCorner>,
        /// Projection or transform failure.
        error: UvMappingError,
    },
    /// The proposed missing index is already an authored row.
    MissingIndexCollision {
        /// Independently indexed stream with an ambiguous row.
        stream: PolygonStream,
        /// Offending index.
        index: i64,
    },
    /// A new channel has unselected corners. Supply a missing index.
    MissingIndex(SourceCorner),
    /// The output row exceeds the index type or collides with the missing index.
    RowOverflow(usize),
}

impl core::fmt::Display for IndexedUvMappingError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "cannot map polygon UVs: {self:?}")
    }
}
impl core::error::Error for IndexedUvMappingError {}

// An authored seam on either side must survive even when mapped values coincide.
type RowKey = (usize, usize, [u32; 2]);

/// Reusable target channel and mapping report for [`map_indexed_uvs`].
#[derive(Debug, Default)]
pub struct IndexedUvOutput<I> {
    /// Original independent target rows followed by changed rows. Direct
    /// channels carry one result per original corner.
    pub values: Vec<[f32; 2]>,
    /// One row per original corner. Empty for direct corner values.
    pub indices: Vec<I>,
    /// Faces are zero-based offsets into the original polygon buffer.
    pub report: UvOutput<usize>,
    direct: bool,
    inputs: Vec<UvInput>,
    corners: Vec<usize>,
    projection: UvMappingScratch,
    mapped: UvFaceMapping,
    rows: HashMap<RowKey, I>,
}

impl<I> IndexedUvOutput<I> {
    /// Borrow the resulting target channel for display or further editing.
    /// Resolve remaining missing rows before rendering the affected corners.
    pub fn attribute(&self) -> PolygonAttribute<'_, I, 2> {
        if self.direct {
            PolygonAttribute::Corner(&self.values)
        } else {
            PolygonAttribute::IndexedCorner {
                values: &self.values,
                indices: &self.indices,
            }
        }
    }

    fn clear(&mut self) {
        self.values.clear();
        self.indices.clear();
        self.rows.clear();
        self.report.faces.clear();
        self.report.fallback_faces.clear();
        self.report.wide_periodic_faces.clear();
        self.report = UvOutput {
            faces: core::mem::take(&mut self.report.faces),
            fallback_faces: core::mem::take(&mut self.report.fallback_faces),
            wide_periodic_faces: core::mem::take(&mut self.report.wide_periodic_faces),
            ..Default::default()
        };
    }
}

#[derive(Clone, Copy)]
struct Channel<'a, I, const N: usize> {
    attr: PolygonAttribute<'a, I, N>,
    values: &'a [[f32; N]],
    stream: PolygonStream,
    missing: Option<I>,
}

impl<'a, I: Copy + Into<i64>, const N: usize> Channel<'a, I, N> {
    fn new(
        polygons: &IndexedPolygons<'_, I>,
        attr: PolygonAttribute<'a, I, N>,
        stream: PolygonStream,
        missing: Option<I>,
    ) -> Result<Self, IndexedUvMappingError> {
        let (values, expected, actual) = match attr {
            PolygonAttribute::Vertex(v) => (v, polygons.positions().len(), v.len()),
            PolygonAttribute::Face(v) => (v, polygons.faces().len(), v.len()),
            PolygonAttribute::Corner(v) => (v, polygons.corner_count(), v.len()),
            PolygonAttribute::IndexedCorner { values, indices } => {
                if let Some(index) = missing.map(Into::into)
                    && usize::try_from(index).is_ok_and(|i| i < values.len())
                {
                    return Err(IndexedUvMappingError::MissingIndexCollision { stream, index });
                }
                (values, polygons.corner_count(), indices.len())
            }
        };
        if actual != expected {
            return Err(IndexedUvMappingError::Attribute(
                PolygonRenderError::Length {
                    stream,
                    expected,
                    actual,
                },
            ));
        }
        Ok(Self {
            attr,
            values,
            stream,
            missing,
        })
    }

    fn row(
        &self,
        source: SourceCorner,
        flat: usize,
        vertex: usize,
    ) -> Result<Option<usize>, IndexedUvMappingError> {
        Ok(Some(match self.attr {
            PolygonAttribute::Vertex(_) => vertex,
            PolygonAttribute::Face(_) => source.face,
            PolygonAttribute::Corner(_) => flat,
            PolygonAttribute::IndexedCorner { indices, .. } => {
                let index = indices[flat].into();
                if self.missing.map(Into::into) == Some(index) {
                    return Ok(None);
                }
                usize::try_from(index)
                    .ok()
                    .filter(|&i| i < self.values.len())
                    .ok_or(IndexedUvMappingError::Attribute(
                        PolygonRenderError::Index {
                            stream: self.stream,
                            source,
                            index,
                            values: self.values.len(),
                        },
                    ))?
            }
        }))
    }

    fn indexed(&self) -> bool {
        matches!(self.attr, PolygonAttribute::IndexedCorner { .. })
    }

    fn key(&self, flat: usize) -> usize {
        match self.attr {
            PolygonAttribute::IndexedCorner { indices, .. } => {
                usize::try_from(indices[flat].into()).unwrap_or(usize::MAX)
            }
            _ => usize::MAX,
        }
    }
}

/// Map borrowed polygon loops without building topology, triangulating, or
/// changing the source geometry. Select faces by original zero-based offset.
/// The projection, transform, seam and pole policies match [`super::map_uvs`].
///
/// Only the target channel is returned. Independently indexed target rows
/// are retained verbatim, including equal-valued seams. Changed corners share
/// a new row only when both independent row identities and result bits agree.
/// Without independent indices, complete output is in direct corner order.
/// Use [`IndexedUvOutput::attribute`] for either layout. Retain `out` across
/// calls to reuse the buffers.
///
/// # Errors
///
/// The complete target must have a valid layout and row references so
/// appending rows cannot accidentally make an invalid reference valid.
/// Source-only values and normals are read at selected, participating
/// corners. Missing-only writes retain authored target values, including
/// geometric context for angular mapping. A refused operation clears `out`.
///
/// ```
/// use exedra_mesh::IndexedPolygons;
/// use exedra_mesh_ops::uv::*;
/// let positions = [[0.,0.,0.], [1.,0.,0.], [0.,1.,0.]];
/// let mesh = IndexedPolygons::new(&positions, &[3_i32], &[0,1,2])?;
/// let mut out = IndexedUvOutput::default();
/// map_indexed_uvs(&mesh, IndexedUvChannels::default(), &UvMappingParams {
///     scope: UvScope::WholeMesh,
///     mapping: UvMapping { projection: UvProjection::Planar(UvFrame::XY),
///                          transform: UvTransform::IDENTITY },
///     options: UvMappingOptions::default(),
///     write_missing_only: false,
/// }, &mut out)?;
/// assert_eq!(out.values, [[0.,0.], [1.,0.], [0.,1.]]);
/// # Ok::<(), Box<dyn core::error::Error>>(())
/// ```
pub fn map_indexed_uvs<I: Copy + Into<i64> + TryFrom<usize>>(
    polygons: &IndexedPolygons<'_, I>,
    channels: IndexedUvChannels<'_, I>,
    params: &UvMappingParams<usize>,
    out: &mut IndexedUvOutput<I>,
) -> Result<(), IndexedUvMappingError> {
    out.clear();
    out.map(polygons, channels, params)
        .inspect_err(|_| out.clear())
}

impl<I: Copy + Into<i64> + TryFrom<usize>> IndexedUvOutput<I> {
    fn map(
        &mut self,
        polygons: &IndexedPolygons<'_, I>,
        channels: IndexedUvChannels<'_, I>,
        params: &UvMappingParams<usize>,
    ) -> Result<(), IndexedUvMappingError> {
        use IndexedUvMappingError as Error;
        params.mapping.validate().map_err(|error| Error::Mapping {
            source: None,
            error,
        })?;
        let projection = params.mapping.projection;
        let angular = projection.periodic_axes().into_iter().any(|x| x);
        let channel = |set| {
            channels
                .get(set)
                .map(|a| Channel::new(polygons, a, stream(set), channels.missing_index))
                .transpose()
        };
        let target = channel(params.options.target)?;
        let input = if projection.uses_existing() {
            channel(params.options.source)?
        } else {
            None
        };
        let normals = if matches!(projection, UvProjection::Box(_)) {
            channels
                .normals
                .map(|a| Channel::new(polygons, a, PolygonStream::Normal, channels.missing_index))
                .transpose()?
        } else {
            None
        };
        let missing = channels.missing_index;
        let count = polygons.faces().len();
        let report = &mut self.report;
        match &params.scope {
            UvScope::WholeMesh => report.faces.extend(0..count),
            UvScope::FaceSet(faces) => {
                report.faces.extend_from_slice(faces);
                report.faces.sort_unstable();
                report.faces.dedup();
                report.selections_canonicalized = report.faces != *faces;
                if let Some(&face) = report.faces.iter().find(|&&f| f >= count) {
                    return Err(Error::InvalidFace(face));
                }
            }
        }
        self.direct = (target.is_some() || report.faces.len() == count)
            && !target.is_some_and(|t| t.indexed())
            && !input.is_some_and(|t| t.indexed());
        let estimate = target.or(input).map_or(0, |t| {
            t.values
                .len()
                .min(polygons.corner_count())
                .min(report.faces.len().saturating_mul(4))
        });
        if self.direct {
            self.values.reserve(polygons.corner_count());
        } else {
            self.indices.reserve(polygons.corner_count());
            if let Some(target) = target {
                self.values.extend_from_slice(target.values);
            }
        }
        let mut selected = 0;
        let mut start = 0;
        for (face, vertices) in polygons.faces().enumerate() {
            let base = start;
            start += vertices.len();
            let active = self.report.faces.get(selected) == Some(&face);
            selected += usize::from(active);
            if let Some(t) = target {
                for (corner, &v) in vertices.iter().enumerate() {
                    let vertex = usize::try_from(v.into()).expect("validated vertex");
                    let row = t.row(SourceCorner { face, corner }, base + corner, vertex)?;
                    if self.direct {
                        self.values.push(t.values[row.expect("direct row")]);
                    } else {
                        self.indices.push(match row {
                            Some(row) => encode(row, missing)?,
                            None => missing.expect("explicit missing row"),
                        });
                    }
                }
            } else if !active && !vertices.is_empty() {
                let row = missing.ok_or(Error::MissingIndex(SourceCorner { face, corner: 0 }))?;
                self.indices.resize(start, row);
            }
            if !active {
                continue;
            }
            let authored = |flat: usize| {
                target.is_some()
                    && (self.direct || Some(self.indices[flat].into()) != missing.map(Into::into))
            };
            if angular && params.write_missing_only && (base..start).all(authored) {
                self.report.corners_skipped_existing += vertices.len() as u64;
                continue;
            }
            let geometric = if projection.uses_normals() {
                polygons.geometric_normal(vertices).unwrap_or([0.; 3])
            } else {
                [0.; 3]
            };
            self.corners.clear();
            self.inputs.clear();
            for (corner, &v) in vertices.iter().enumerate() {
                let flat = base + corner;
                let source = SourceCorner { face, corner };
                let vertex = usize::try_from(v.into()).expect("validated vertex");
                let position = polygons.positions()[vertex];
                if projection.uses_normals() && !position.into_iter().all(f32::is_finite) {
                    return Err(Error::Mapping {
                        source: Some(source),
                        error: UvMappingError::NumericLimit,
                    });
                }
                if params.write_missing_only && !angular && authored(flat) {
                    self.report.corners_skipped_existing += 1;
                    continue;
                }
                let normal = if let Some(n) = normals {
                    n.row(source, flat, vertex)?
                        .map_or(geometric, |row| n.values[row].map(f64::from))
                } else {
                    geometric
                };
                let existing = match input {
                    Some(u) => u.row(source, flat, vertex)?.map(|i| u.values[i]),
                    None => None,
                };
                self.corners.push(corner);
                self.inputs.push(UvInput {
                    position,
                    normal,
                    existing,
                });
            }
            params
                .mapping
                .map_face_into(
                    &self.inputs,
                    params.options.seams,
                    params.options.poles,
                    &mut self.projection,
                    &mut self.mapped,
                )
                .map_err(|e| Error::Mapping {
                    source: e.corner.map(|i| SourceCorner {
                        face,
                        corner: self.corners[i],
                    }),
                    error: e.error,
                })?;
            self.report.record_projection(Some(face), &self.mapped);
            self.write_face(
                base,
                target,
                input,
                missing,
                estimate,
                params.write_missing_only,
            )?;
        }
        self.report.scratch_bytes = (self.inputs.capacity() * size_of::<UvInput>()
            + self.corners.capacity() * size_of::<usize>()
            + self.projection.retained_bytes()
            + self.mapped.uvs.capacity() * size_of::<[f32; 2]>()
            + self.rows.capacity() * size_of::<(RowKey, I)>())
            as u64;
        Ok(())
    }

    // Only this step changes row references. Preserve a shared old row when
    // just one face using it is selected, and split only on identity or bits.
    fn write_face(
        &mut self,
        base: usize,
        target: Option<Channel<'_, I, 2>>,
        input: Option<Channel<'_, I, 2>>,
        missing: Option<I>,
        estimate: usize,
        write_missing_only: bool,
    ) -> Result<(), IndexedUvMappingError> {
        let report = &mut self.report;
        for (&corner, &uv) in self.corners.iter().zip(&self.mapped.uvs) {
            let flat = base + corner;
            let old = target.and_then(|t| {
                if self.direct {
                    Some(self.values[flat])
                } else {
                    let row = self.indices[flat].into();
                    (Some(row) != missing.map(Into::into))
                        .then(|| t.values[usize::try_from(row).expect("checked row")])
                }
            });
            if write_missing_only && old.is_some() {
                report.corners_skipped_existing += 1;
                continue;
            }
            include_bounds(&mut report.mapped_bounds, uv);
            let bits = uv.map(f32::to_bits);
            if old.is_some_and(|prior| prior.map(f32::to_bits) == bits) {
                report.corners_unchanged += 1;
                continue;
            }
            if self.direct {
                if target.is_some() {
                    self.values[flat] = uv;
                } else {
                    self.values.push(uv);
                }
            } else {
                // Size for the selected rows on the first real change.
                // A no-op transform never needs a remapping table.
                if self.rows.capacity() == 0 {
                    self.rows.reserve(estimate);
                }
                let key = (
                    target
                        .filter(|_| old.is_some())
                        .map_or(usize::MAX, |t| t.key(flat)),
                    input.map_or(usize::MAX, |u| u.key(flat)),
                    bits,
                );
                let row = match self.rows.entry(key) {
                    hashbrown::hash_map::Entry::Occupied(e) => *e.get(),
                    hashbrown::hash_map::Entry::Vacant(e) => {
                        let row = encode(self.values.len(), missing)?;
                        self.values.push(uv);
                        e.insert(row);
                        row
                    }
                };
                if target.is_some() {
                    self.indices[flat] = row;
                } else {
                    self.indices.push(row);
                }
            }
            report.corners_written += 1;
        }

        Ok(())
    }
}

fn encode<I: Copy + Into<i64> + TryFrom<usize>>(
    row: usize,
    missing: Option<I>,
) -> Result<I, IndexedUvMappingError> {
    I::try_from(row)
        .ok()
        .filter(|&i| Some(i.into()) != missing.map(Into::into))
        .ok_or(IndexedUvMappingError::RowOverflow(row))
}

#[cfg(test)]
mod tests;
