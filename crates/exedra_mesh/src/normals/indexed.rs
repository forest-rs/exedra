// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Corner smoothing on source loops. No editable topology or triangulation.

use alloc::vec::Vec;
use core::ops::Range;
use exedra_math::{add, narrow, normalize, scale};

use super::{FaceNormalData, NormalParams, interior_angle};
use crate::SourceCorner;

/// Smoothing policy and optional connectivity data for [`indexed_corner_normals`].
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct IndexedNormalParams<'a> {
    /// Weighting and optional dihedral threshold in degrees, inclusive from 0 to 180.
    pub normals: NormalParams,
    /// One flag per source corner, in flattened loop order. A true flag marks
    /// the edge from that corner to the next (last to first for a closing edge).
    /// Either incident face can make an edge sharp.
    pub sharp_edges: Option<&'a [bool]>,
    /// One equality label per position, for example [`crate::WeldedPositions::remap`].
    /// Labels replace indices only when matching endpoints. They need not be
    /// dense, but must be distinct within each face. Positions stay unchanged.
    pub vertex_labels: Option<&'a [u32]>,
}

/// Input or smoothing failure from [`indexed_corner_normals`]. Offsets are zero-based.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum IndexedNormalError {
    /// The requested automatic sharp angle is outside 0..=180 or nonfinite.
    InvalidSharpAngle,
    /// The label count differs from the number of source positions.
    VertexLabelCount {
        /// Number of positions.
        expected: usize,
        /// Number of labels supplied.
        actual: usize,
    },
    /// The flag count differs from the total number of source corners.
    SharpEdgeCount {
        /// Number of corners.
        expected: usize,
        /// Number of flags supplied.
        actual: usize,
    },
    /// A source index is negative, exceeds `u32`, or is outside the position slice.
    InvalidIndex {
        /// Original face and local corner.
        source: SourceCorner,
        /// Value as supplied, preserving its sign.
        index: i64,
        /// Number of positions.
        vertex_count: usize,
    },
    /// A referenced position has a nonfinite coordinate.
    NonFinitePosition {
        /// Original face and local corner.
        source: SourceCorner,
        /// Source position offset.
        index: u32,
    },
    /// Two corners of one loop have the same connectivity label or source index.
    RepeatedLabel {
        /// Second occurrence in the face.
        source: SourceCorner,
        /// Local corner offset of the first occurrence.
        first: usize,
        /// Repeated endpoint label.
        label: u32,
    },
    /// An outgoing edge has identical endpoint positions.
    CoincidentEdge {
        /// Start corner of the zero-length edge.
        source: SourceCorner,
    },
    /// A loop has fewer than three corners or zero oriented area.
    DegenerateFace {
        /// Original face offset.
        face: usize,
    },
    /// Weighted contributions to a smoothing group have no resultant direction.
    UndefinedNormal {
        /// First source corner of the group.
        source: SourceCorner,
    },
}

impl core::fmt::Display for IndexedNormalError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "cannot derive indexed corner normals: {self:?}")
    }
}

impl core::error::Error for IndexedNormalError {}

/// Derives a unit normal for every source polygon corner without building a [`crate::Mesh`].
///
/// Borrow signed or unsigned loops as for [`crate::partition_faces`]. The result
/// follows input face order, then local corner order, with no closing duplicate.
/// Face normals use oriented polygon area, including for warped faces. Weights
/// and angular cuts follow [`crate::Mesh::derive_corner_normals`].
///
/// Smoothing joins corresponding endpoints only across edges used exactly twice
/// in opposite directions. Sharp edges, boundaries, non-manifold edges and
/// inconsistent winding block traversal. A point contact does not join fans.
/// Contributions accumulate in source order, independent of edge sort order.
///
/// Only referenced positions must be finite. Each loop needs at least three
/// distinct endpoint labels, no repeated labels, no zero-length edges and
/// nonzero oriented area. This does not check for self-intersections. Errors
/// include cancellation of a whole group's weighted normal. No partial result
/// is returned. Storage is linear in corners and edges are sorted in place.
///
/// ```
/// use exedra_mesh::{IndexedNormalParams, indexed_corner_normals};
///
/// let positions = [[0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]];
/// let faces: &[[i32; 3]] = &[[0, 1, 2], [1, 0, 3]];
/// let normals = indexed_corner_normals(&positions, faces, &IndexedNormalParams::default())?;
/// assert_eq!(normals[0], normals[4]); // shared vertex 0
/// assert_eq!(normals[2], [0., 0., 1.]); // first face only
/// # Ok::<(), exedra_mesh::IndexedNormalError>(())
/// ```
pub fn indexed_corner_normals<I: Copy + Into<i64>>(
    positions: &[[f32; 3]],
    face_loops: impl IntoIterator<Item = impl AsRef<[I]>>,
    params: &IndexedNormalParams<'_>,
) -> Result<Vec<[f32; 3]>, IndexedNormalError> {
    if let Some(labels) = params.vertex_labels
        && labels.len() != positions.len()
    {
        return Err(IndexedNormalError::VertexLabelCount {
            expected: positions.len(),
            actual: labels.len(),
        });
    }
    if params
        .normals
        .auto_sharp_angle_degrees
        .is_some_and(|v| !(0.0..=180.0).contains(&v))
    {
        return Err(IndexedNormalError::InvalidSharpAngle);
    }

    let mut loops = face_loops.into_iter().peekable();
    // Reserve for common uniform triangle and quad buffers. A large first
    // polygon must not multiply its full width by the remaining face count.
    let count = match loops.size_hint() {
        (lower, Some(_)) => lower,
        _ => 0,
    };
    let width = loops.peek().map_or(0, |face| face.as_ref().len().min(4));
    let mut faces = Vec::with_capacity(count);
    let mut edges = Vec::with_capacity(count * width);
    let mut sums = Vec::with_capacity(count * width);
    let mut points = Vec::new();
    let mut partials = Vec::new();
    for (face, input) in loops.enumerate() {
        points.clear();
        for (corner, &raw) in input.as_ref().iter().enumerate() {
            let source = SourceCorner { face, corner };
            let index = raw.into();
            let index = u32::try_from(index)
                .ok()
                .filter(|&i| usize::try_from(i).is_ok_and(|i| i < positions.len()))
                .ok_or(IndexedNormalError::InvalidIndex {
                    source,
                    index,
                    vertex_count: positions.len(),
                })?;
            let position = positions[index as usize];
            if !position.iter().all(|x| x.is_finite()) {
                return Err(IndexedNormalError::NonFinitePosition { source, index });
            }
            let label = params
                .vertex_labels
                .map_or(index, |labels| labels[index as usize]);
            points.push((position, label));
        }
        if points.len() < 3 {
            return Err(IndexedNormalError::DegenerateFace { face });
        }

        let start = edges.len();
        let corners = start..start + points.len();
        for (i, &(point, from)) in points.iter().enumerate() {
            let (next, to) = points[(i + 1) % points.len()];
            if point == next {
                return Err(IndexedNormalError::CoincidentEdge {
                    source: SourceCorner { face, corner: i },
                });
            }
            edges.push(Edge {
                from,
                to,
                face,
                corner: start + i,
            });
        }
        // Reuse the edge buffer to check label uniqueness even on large loops.
        let current = &mut edges[corners.clone()];
        current.sort_unstable_by_key(|e| (e.from, e.corner));
        for pair in current.windows(2) {
            if pair[0].from == pair[1].from {
                return Err(IndexedNormalError::RepeatedLabel {
                    source: SourceCorner {
                        face,
                        corner: pair[1].corner - start,
                    },
                    first: pair[0].corner - start,
                    label: pair[0].from,
                });
            }
        }

        let data = crate::polygon_area::area_vector_with_scratch(
            || points.iter().map(|&(point, _)| Some(point)),
            &mut partials,
        )
        .and_then(FaceNormalData::from_area_vector)
        .ok_or(IndexedNormalError::DegenerateFace { face })?;
        faces.push(Face { corners, data });
        for (i, &(point, _)) in points.iter().enumerate() {
            let weight = data.weight(params.normals.weight_mode, || {
                let prev = points[if i == 0 { points.len() - 1 } else { i - 1 }].0;
                let next = points[(i + 1) % points.len()].0;
                interior_angle(prev, point, next, data.unit)
            });
            sums.push(scale(data.unit, weight));
        }
    }
    if let Some(flags) = params.sharp_edges
        && flags.len() != edges.len()
    {
        return Err(IndexedNormalError::SharpEdgeCount {
            expected: edges.len(),
            actual: flags.len(),
        });
    }
    let parents = smooth_groups(edges, &faces, params);
    finish(parents, sums, &faces)
}

struct Face {
    corners: Range<usize>,
    data: FaceNormalData,
}

struct Edge {
    from: u32,
    to: u32,
    face: usize,
    corner: usize,
}

impl Edge {
    fn key(&self) -> (u32, u32) {
        (self.from.min(self.to), self.from.max(self.to))
    }

    fn next(&self, faces: &[Face]) -> usize {
        let range = &faces[self.face].corners;
        if self.corner + 1 == range.end {
            range.start
        } else {
            self.corner + 1
        }
    }
}

fn smooth_groups(
    mut edges: Vec<Edge>,
    faces: &[Face],
    params: &IndexedNormalParams<'_>,
) -> Vec<usize> {
    let mut parents: Vec<_> = (0..edges.len()).collect();
    edges.sort_unstable_by_key(Edge::key);
    for group in edges.chunk_by(|a, b| a.key() == b.key()) {
        let [a, b] = group else { continue };
        if a.from != b.to || a.face == b.face {
            continue;
        }
        if params
            .sharp_edges
            .is_some_and(|flags| flags[a.corner] || flags[b.corner])
        {
            continue;
        }
        if params
            .normals
            .auto_sharp_angle_degrees
            .is_some_and(|limit| faces[a.face].data.exceeds_angle(faces[b.face].data, limit))
        {
            continue;
        }
        crate::partition::union(&mut parents, a.corner, b.next(faces));
        crate::partition::union(&mut parents, b.corner, a.next(faces));
    }
    parents
}

fn finish(
    mut parents: Vec<usize>,
    mut sums: Vec<[f64; 3]>,
    faces: &[Face],
) -> Result<Vec<[f32; 3]>, IndexedNormalError> {
    // Union always points back to an earlier corner. Its parent is already
    // the root, so a forward pass gathers contributions in source order.
    for i in 0..parents.len() {
        let root = parents[parents[i]];
        parents[i] = root;
        if root != i {
            sums[root] = add(sums[root], sums[i]);
        }
    }
    let mut normals = Vec::with_capacity(parents.len());
    for (i, root) in parents.into_iter().enumerate() {
        let normal = if i == root {
            let unit = normalize(sums[i]).ok_or_else(|| {
                let face = faces.partition_point(|f| f.corners.end <= i);
                let source = SourceCorner {
                    face,
                    corner: i - faces[face].corners.start,
                };
                IndexedNormalError::UndefinedNormal { source }
            })?;
            narrow(unit)
        } else {
            normals[root]
        };
        normals.push(normal);
    }
    Ok(normals)
}

#[cfg(test)]
mod tests;
