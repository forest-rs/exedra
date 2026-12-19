// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use alloc::vec::Vec;
use core::fmt;

use exedra_math::{dot, norm, sub};

use crate::{PartitionError, polygon_area::area_vector_with_scratch};

/// Geometric measurements of one source loop in the coordinates supplied
/// to [`indexed_face_quality`]. Distances use input units.
#[derive(Clone, Copy, Debug, PartialEq)]
#[non_exhaustive]
pub struct FaceQuality {
    /// Zero-based face offset in input order.
    pub face: usize,
    /// Magnitude of half the sum of successive position cross products,
    /// in squared input units. Equals area for simple planar polygons.
    /// Crossed loops can cancel and warped faces have no unique surface area.
    pub vector_area: f64,
    /// Sum of boundary edge lengths, including the closing edge.
    pub perimeter: f64,
    /// Minimum boundary edge length. Zero includes coincident positions
    /// with different source indices.
    pub shortest_edge: f64,
    /// Width of the slab enclosing the vertices along the area normal.
    /// Zero for triangles with a defined normal, absent for zero vector area.
    /// This floating-point estimate can be noisy near cancellation. Use
    /// [`crate::prepare_indexed_polygons`] for exact coplanarity checks.
    pub plane_span: Option<f64>,
}

impl FaceQuality {
    /// Scale-independent compactness `4π × vector_area / perimeter²`.
    ///
    /// A square scores π/4. Narrow strips, concavities and cancellation
    /// can all lower the score. A collapsed loop scores zero by convention.
    /// Choose a cutoff appropriate for the expected shapes.
    #[must_use]
    pub fn compactness(&self) -> f64 {
        if self.perimeter == 0.0 {
            return 0.0;
        }
        4.0 * core::f64::consts::PI * self.vector_area / (self.perimeter * self.perimeter)
    }
}

/// First input problem on one face. Later faces remain measurable.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FaceQualityError {
    /// Source index outside the position buffer or the `u32` range.
    InvalidIndex(PartitionError),
    /// A referenced position contains a non-finite coordinate.
    NonFinitePosition {
        /// Source face offset.
        face: usize,
        /// Local corner offset.
        corner: usize,
        /// Source position row.
        index: u32,
    },
    /// Fewer than three corners, after validating all references.
    TooFewCorners {
        /// Source face offset.
        face: usize,
        /// Supplied corner count.
        corners: usize,
    },
}

impl fmt::Display for FaceQualityError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidIndex(e) => e.fmt(f),
            Self::NonFinitePosition {
                face,
                corner,
                index,
            } => write!(
                f,
                "face {face} corner {corner} references non-finite position {index}"
            ),
            Self::TooFewCorners { face, corners } => write!(
                f,
                "face {face} has {corners} corners, expected at least three"
            ),
        }
    }
}

impl core::error::Error for FaceQualityError {}

/// Measure borrowed signed or unsigned face loops without constructing topology.
///
/// Yields one result per loop in source order. Only referenced positions
/// are inspected. Invalid references and non-finite coordinates are reported
/// in corner order. Repeated positions and zero-area loops yield measurements.
/// No welding, triangulation or implicit thresholds are applied.
///
/// Arithmetic uses `f64`, with an exact summation fallback for uncertain
/// area signs. Scratch storage is reused across faces. Consumers can count
/// findings or collect only selected offsets for [`crate::FaceCompactor`].
///
/// ```
/// use exedra_mesh::indexed_face_quality;
/// let points = [[0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [0., 0.001, 0.]];
/// let mut narrow = Vec::new();
/// for result in indexed_face_quality(&points, [[0_i32, 1, 2], [0, 1, 3]]) {
///     let quality = result?;
///     if quality.compactness() < 0.01 {
///         narrow.push(quality.face);
///     }
/// }
/// assert_eq!(narrow, [1]);
/// # Ok::<(), exedra_mesh::FaceQualityError>(())
/// ```
pub fn indexed_face_quality<I: Copy + Into<i64>>(
    positions: &[[f32; 3]],
    face_loops: impl IntoIterator<Item = impl AsRef<[I]>>,
) -> impl Iterator<Item = Result<FaceQuality, FaceQualityError>> {
    let mut large = Vec::new();
    let mut partials = Vec::new();
    face_loops
        .into_iter()
        .enumerate()
        .map(move |(face, input)| {
            let indices = input.as_ref();
            let mut small = [[0.0; 3]; 4];
            let points = if indices.len() <= small.len() {
                &mut small[..indices.len()]
            } else {
                large.resize(indices.len(), [0.0; 3]);
                large.as_mut_slice()
            };
            for (corner, (&raw, point)) in indices.iter().zip(points.iter_mut()).enumerate() {
                let index = raw.into();
                let invalid = || {
                    FaceQualityError::InvalidIndex(PartitionError {
                        face,
                        corner,
                        index,
                        vertex_count: positions.len(),
                    })
                };
                let index = u32::try_from(index).map_err(|_| invalid())?;
                *point = *positions.get(index as usize).ok_or_else(invalid)?;
                if !point.iter().all(|x| x.is_finite()) {
                    return Err(FaceQualityError::NonFinitePosition {
                        face,
                        corner,
                        index,
                    });
                }
            }
            if points.len() < 3 {
                return Err(FaceQualityError::TooFewCorners {
                    face,
                    corners: points.len(),
                });
            }
            Ok(measure(face, points, &mut partials))
        })
}

fn measure(face: usize, points: &[[f32; 3]], partials: &mut Vec<f64>) -> FaceQuality {
    let area = area_vector_with_scratch(|| points.iter().copied().map(Some), partials)
        .expect("at least three finite f32 positions");
    let magnitude = norm(area);
    let origin = points[0].map(f64::from);
    let mut previous = points[points.len() - 1].map(f64::from);
    let mut shortest_edge = f64::INFINITY;
    let mut perimeter = 0.0;
    let (mut low, mut high) = (0.0_f64, 0.0_f64);
    for point in points {
        let p = point.map(f64::from);
        let length = norm(sub(p, previous));
        shortest_edge = shortest_edge.min(length);
        perimeter += length;
        if points.len() > 3 {
            let projection = dot(sub(p, origin), area);
            low = low.min(projection);
            high = high.max(projection);
        }
        previous = p;
    }
    FaceQuality {
        face,
        vector_area: magnitude * 0.5,
        perimeter,
        shortest_edge,
        plane_span: (magnitude > 0.0).then(|| (high - low) / magnitude),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::FaceCompactor;

    #[test]
    fn selected_faces_extract_with_original_corner_ranges_at_any_scale() {
        let indices = [0_i32, 1, 2, 3, 0, 1, 4, 0, 1, 2];
        for scale in [1.0e-30, 1.0, 1.0e30] {
            let points = [
                [0., 0., 0.],
                [scale, 0., 0.],
                [scale, scale, 0.],
                [0., scale, 0.],
                [0., scale * 0.001, 0.],
            ];
            let loops = [&indices[..4], &indices[4..7], &indices[7..]];
            let mut selected = Vec::new();
            for row in indexed_face_quality(&points, loops) {
                let q = row.unwrap();
                assert_eq!(q.plane_span, Some(0.0));
                if q.face == 0 {
                    assert_eq!(q.vector_area, f64::from(scale) * f64::from(scale));
                    assert_eq!(q.shortest_edge, f64::from(scale));
                    assert!((q.compactness() - core::f64::consts::FRAC_PI_4).abs() < 1e-14);
                }
                if q.compactness() < 0.01 {
                    selected.push(q.face);
                }
            }
            let mut compactor = FaceCompactor::new(&indices, [4, 3, 3], points.len()).unwrap();
            let part = compactor.compact(&selected).unwrap();
            assert_eq!(part.source_faces(), [1]);
            assert_eq!(part.source_vertices(), [0, 1, 4]);
            assert!(part.source_corner_ranges().eq(core::iter::once(4..7)));
        }
    }

    #[test]
    fn errors_keep_original_offsets_and_do_not_hide_later_faces() {
        let points = [[0.; 3], [1.; 3], [f32::NAN; 3]];
        let loops: &[&[i32]] = &[&[], &[1, -1], &[0, 2, 1], &[0, 1, 0]];
        let mut rows = indexed_face_quality(&points, loops);
        assert_eq!(
            rows.next().unwrap(),
            Err(FaceQualityError::TooFewCorners {
                face: 0,
                corners: 0
            })
        );
        assert_eq!(
            rows.next().unwrap(),
            Err(FaceQualityError::InvalidIndex(PartitionError {
                face: 1,
                corner: 1,
                index: -1,
                vertex_count: 3
            }))
        );
        assert_eq!(
            rows.next().unwrap(),
            Err(FaceQualityError::NonFinitePosition {
                face: 2,
                corner: 1,
                index: 2
            })
        );
        let q = rows.next().unwrap().unwrap();
        assert_eq!((q.face, q.shortest_edge, q.plane_span), (3, 0., None));
        assert!(rows.next().is_none());
    }

    #[test]
    fn cancelled_area_and_collapsed_edges_are_independent() {
        let points = [
            [0., 0., 0.],
            [1., 1., 0.],
            [0., 1., 0.],
            [1., 0., 0.],
            [-0., 0., 0.],
        ];
        let loops: &[&[u32]] = &[&[0, 1, 2, 3], &[0, 3, 1, 2], &[0, 3, 1, 2, 4], &[0, 4, 0]];
        let mut rows = indexed_face_quality(&points, loops);
        let crossed = rows.next().unwrap().unwrap();
        assert_eq!(
            (
                crossed.vector_area,
                crossed.shortest_edge,
                crossed.plane_span
            ),
            (0., 1., None)
        );
        let square = rows.next().unwrap().unwrap();
        let repeated = rows.next().unwrap().unwrap();
        assert_eq!(
            (repeated.vector_area, repeated.shortest_edge),
            (square.vector_area, 0.)
        );
        let collapsed = rows.next().unwrap().unwrap();
        assert_eq!((collapsed.perimeter, collapsed.compactness()), (0., 0.));
    }

    #[test]
    fn plane_span_ignores_translation_and_loop_direction() {
        let points = [[0., 0., 1.], [2., 0., -1.], [2., 2., 1.], [0., 2., -1.]]
            .map(|p| p.map(|x| x + 1_000_000.));
        for row in indexed_face_quality(&points, [[0, 1, 2, 3], [2, 1, 0, 3]]) {
            let q = row.unwrap();
            assert_eq!((q.vector_area, q.plane_span), (4., Some(2.)));
        }
    }

    #[test]
    fn extreme_triangle_keeps_small_area_despite_cancellation() {
        let big = f32::MAX;
        let points = [[big, big, 0.], [0., 0., 0.], [1., 0., 0.]];
        let q = indexed_face_quality(&points, [[0, 1, 2]])
            .next()
            .unwrap()
            .unwrap();
        assert_eq!(q.vector_area, 0.5 * f64::from(big));
        assert!(q.compactness() > 0.);
        let tiny = f32::from_bits(1);
        let points = [[0., 0., 0.], [tiny, 0., 0.], [0., tiny, 0.]];
        let q = indexed_face_quality(&points, [[0, 1, 2]])
            .next()
            .unwrap()
            .unwrap();
        assert_eq!(q.vector_area, 0.5 * f64::from(tiny) * f64::from(tiny));
    }
}
