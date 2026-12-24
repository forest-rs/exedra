// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::{Row, SimplifyError};
use crate::uv::quality::{self, UvQualityIssue, UvQualityLimits};
use exedra_math::predicates::{Orientation, orient2d};
use exedra_mesh::SourceCorner;

/// One borrowed texture map whose seams and local orientation must survive.
///
/// Indexed maps preserve distinct row identities even when UV values coincide.
/// Unindexed corners compare by exact component equality, including signed zero.
/// Every corner stream follows the flat order of the input triangles.
#[derive(Clone, Copy, Debug)]
#[non_exhaustive]
pub enum ProtectedUv<'a> {
    /// One coordinate per position, including unreferenced positions.
    Vertex(&'a [[f32; 2]]),
    /// One coordinate per triangle corner.
    Corner(&'a [[f32; 2]]),
    /// Coordinate table and one signed row per corner.
    IndexedI32(&'a [[f32; 2]], &'a [i32]),
    /// Coordinate table and one unsigned row per corner.
    IndexedU32(&'a [[f32; 2]], &'a [u32]),
}

impl ProtectedUv<'_> {
    fn sample(&self, vertex: u32, corner: usize) -> Result<([f32; 2], i64), i64> {
        let (table, index) = match *self {
            Self::Vertex(values) => return Ok((values[vertex as usize], i64::from(vertex))),
            Self::Corner(values) => return Ok((values[corner], 0)),
            Self::IndexedI32(values, indices) => (values, i64::from(indices[corner])),
            Self::IndexedU32(values, indices) => (values, i64::from(indices[corner])),
        };
        usize::try_from(index)
            .ok()
            .and_then(|i| table.get(i))
            .map(|&uv| (uv, index))
            .ok_or(index)
    }

    pub(super) fn validate(&self, set: usize, n: usize, rows: &[Row]) -> Result<(), SimplifyError> {
        let corners = rows.len() * 3;
        let (expected, actual) = match *self {
            Self::Vertex(v) => (n, v.len()),
            Self::Corner(v) => (corners, v.len()),
            Self::IndexedI32(_, v) => (corners, v.len()),
            Self::IndexedU32(_, v) => (corners, v.len()),
        };
        if expected != actual {
            return Err(SimplifyError::UvCount {
                set,
                expected,
                actual,
            });
        }
        for row in rows {
            let mut uv = [[0.; 2]; 3];
            for (corner, point) in uv.iter_mut().enumerate() {
                let source = SourceCorner {
                    face: row.face,
                    corner,
                };
                *point = self
                    .sample(row.ids[corner], row.corners[corner])
                    .map_err(|index| SimplifyError::UvIndex { set, source, index })?
                    .0;
                if !point.iter().all(|x| x.is_finite()) {
                    return Err(SimplifyError::NonFiniteUv { set, source });
                }
            }
            if orientation(uv) == Orientation::Collinear {
                return Err(SimplifyError::DegenerateUv {
                    set,
                    face: row.face,
                });
            }
        }
        Ok(())
    }

    pub(super) fn seam(&self, rows: &[Row], a: SourceCorner, b: SourceCorner) -> bool {
        let endpoint = |s: SourceCorner, offset| {
            let r = &rows[s.face];
            let j = (s.corner + offset) % 3;
            self.sample(r.ids[j], r.corners[j]).expect("validated UV")
        };
        endpoint(a, 0) != endpoint(b, 1) || endpoint(a, 1) != endpoint(b, 0)
    }

    pub(super) fn preserves(&self, row: &Row, j: usize, to: u32, sample: usize) -> bool {
        let mut uv = core::array::from_fn(|i| {
            self.sample(row.ids[i], row.corners[i])
                .expect("validated UV")
                .0
        });
        let before = orientation(uv);
        uv[j] = self.sample(to, sample).expect("validated UV").0;
        orientation(uv) == before
    }
}

fn orientation(uv: [[f32; 2]; 3]) -> Orientation {
    let [a, b, c] = uv.map(|p| p.map(f64::from));
    orient2d(a, b, c)
}

/// Require a protected map to stay within absolute differential bounds.
///
/// Each check uses the same measurements as [UV inspection](crate::uv::quality).
/// The input must already satisfy the bounds. Contractions that would exceed
/// them are skipped, so reduction may stop short of the requested count.
/// These local checks cannot detect overlap between distant triangles.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct UvQualityConstraint {
    /// Index into [the protected maps](super::SimplifyOptions::protected_uvs).
    pub set: usize,
    /// Image dimensions in texels. Use `[1, 1]` for repeats per position unit.
    pub texture_size: [u32; 2],
    /// Inclusive thresholds and reflection policy.
    pub limits: UvQualityLimits,
}

impl UvQualityConstraint {
    pub(super) fn validate(
        &self,
        maps: &[ProtectedUv<'_>],
        positions: &[[f32; 3]],
        rows: &[Row],
    ) -> Result<(), SimplifyError> {
        let set = self.set;
        let map = maps
            .get(set)
            .ok_or(SimplifyError::InvalidUvQuality { set, field: "set" })?;
        if let Some(field) = quality::invalid_limit(self.texture_size, self.limits) {
            return Err(SimplifyError::InvalidUvQuality { set, field });
        }
        for row in rows {
            self.check(map, positions, row.ids, row.corners)
                .map_err(|issue| SimplifyError::UvQuality {
                    set,
                    face: row.face,
                    issue,
                })?;
        }
        Ok(())
    }

    pub(super) fn check(
        &self,
        map: &ProtectedUv<'_>,
        positions: &[[f32; 3]],
        ids: [u32; 3],
        corners: [usize; 3],
    ) -> Result<(), UvQualityIssue> {
        let points = ids.map(|i| positions[i as usize]);
        let uv = core::array::from_fn(|i| map.sample(ids[i], corners[i]).expect("validated UV").0);
        let metrics = quality::measure(points, uv, self.texture_size)?;
        if self.limits.check(metrics).any() {
            return Err(UvQualityIssue::LimitExceeded);
        }
        Ok(())
    }
}
