// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use alloc::vec::Vec;
use core::fmt;
use hashbrown::HashMap;

/// Failure of [position welding](weld_positions). No partial mapping is returned.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WeldError {
    /// The tolerance was negative, infinite or NaN.
    InvalidTolerance,
    /// More than `u32::MAX` input positions were supplied.
    TooManyPositions {
        /// Length of the source slice.
        count: usize,
    },
    /// A coordinate was infinite or NaN.
    NonFinitePosition {
        /// First offending source position.
        index: usize,
    },
}

impl fmt::Display for WeldError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidTolerance => f.write_str("weld tolerance must be finite and non-negative"),
            Self::TooManyPositions { count } => {
                write!(f, "{count} positions exceed the u32 weld limit")
            }
            Self::NonFinitePosition { index } => write!(f, "non-finite position at index {index}"),
        }
    }
}

impl core::error::Error for WeldError {}

/// Correspondence from [welding](weld_positions), borrowing the original coordinates.
///
/// Canonical indices are dense and assigned in order of first occurrence.
/// Only the two index arrays are stored alongside the source slice.
#[derive(Clone, Debug)]
pub struct WeldedPositions<'a> {
    source: &'a [[f32; 3]],
    remap: Vec<u32>,
    representatives: Vec<u32>,
}

impl WeldedPositions<'_> {
    /// Canonical index for every source position, in source order.
    pub fn remap(&self) -> &[u32] {
        &self.remap
    }

    /// Original position index for every canonical index, in increasing source order.
    pub fn representatives(&self) -> &[u32] {
        &self.representatives
    }

    /// Original coordinates of the representatives in canonical order, without allocation.
    pub fn positions(&self) -> impl ExactSizeIterator<Item = [f32; 3]> + '_ {
        self.representatives
            .iter()
            .map(|&i| self.source[i as usize])
    }
}

/// Groups positions by distance without building topology or changing the input.
///
/// The tolerance is an inclusive Euclidean radius in position units. Either
/// signed zero selects exact coordinate equality (`-0.0 == 0.0`). For positive
/// radii, differences, squared distances and the squared radius are computed
/// in `f64`, avoiding overflow and underflow for finite `f32` inputs. Ordinary
/// `f64` rounding applies at the boundary.
///
/// Each position joins the earliest **representative** within range, even when
/// another is closer. Only unmatched points become representatives, so a chain
/// of short steps does not extend the radius. Original coordinates (including
/// zero signs) are preserved. All supplied positions participate, even those
/// unused by faces. To exclude unused positions, compact the input first and
/// retain the original indices of the compacted rows.
///
/// Returns a [`WeldError`] for invalid tolerance, more than `u32::MAX` positions
/// or a non-finite position, in that order.
///
/// ```
/// use exedra_mesh::weld_positions;
///
/// let points = [[0., 0., 0.], [0.75, 0., 0.], [1.5, 0., 0.]];
/// let weld = weld_positions(&points, 1.0)?;
/// assert_eq!(weld.remap(), &[0, 0, 1]);
/// assert_eq!(weld.representatives(), &[0, 2]);
/// assert!(weld.positions().eq([points[0], points[2]]));
/// # Ok::<(), exedra_mesh::WeldError>(())
/// ```
pub fn weld_positions(
    positions: &[[f32; 3]],
    tolerance: f32,
) -> Result<WeldedPositions<'_>, WeldError> {
    if !tolerance.is_finite() || tolerance < 0.0 {
        return Err(WeldError::InvalidTolerance);
    }
    if positions.len() > u32::MAX as usize {
        return Err(WeldError::TooManyPositions {
            count: positions.len(),
        });
    }
    if let Some(index) = positions
        .iter()
        .position(|p| !p.iter().all(|x| x.is_finite()))
    {
        return Err(WeldError::NonFinitePosition { index });
    }
    Ok(weld_validated(positions, tolerance))
}

// The triangle constructor also checks tolerance, but accepts non-finite
// positions as distinct vertices for compatibility with its existing API.
pub(crate) fn weld_validated(positions: &[[f32; 3]], tolerance: f32) -> WeldedPositions<'_> {
    let mut result = WeldedPositions {
        source: positions,
        remap: Vec::with_capacity(positions.len()),
        representatives: Vec::new(),
    };
    weld_counted(&mut result, tolerance);
    result
}

/// Build a dense position table from an incoming stream of corners.
///
/// Uses the same first-representative rule and distance arithmetic as
/// [`weld_positions`]. Only the canonical points and their lookup index are
/// stored. Keep the returned indices in source order to retain correspondence.
///
/// ```
/// use exedra_mesh::PositionIndexer;
/// let mut indexer = PositionIndexer::new(0.0)?;
/// assert_eq!(indexer.insert([0., 1., 0.])?, 0);
/// assert_eq!(indexer.insert([-0., 1., 0.])?, 0);
/// assert_eq!(indexer.into_positions(), [[0., 1., 0.]]);
/// # Ok::<(), exedra_mesh::WeldError>(())
/// ```
#[derive(Debug)]
pub struct PositionIndexer {
    lookup: Lookup,
    positions: Vec<[f32; 3]>,
    count: usize,
}

impl PositionIndexer {
    /// Start an empty stream. Rejects negative or nonfinite tolerances.
    pub fn new(tolerance: f32) -> Result<Self, WeldError> {
        if !tolerance.is_finite() || tolerance < 0.0 {
            return Err(WeldError::InvalidTolerance);
        }
        Ok(Self {
            lookup: Lookup::new(tolerance),
            positions: Vec::new(),
            count: 0,
        })
    }

    /// Return the canonical index for the next point. Previously returned
    /// indices stay valid, including when this insertion fails.
    ///
    /// Rejects nonfinite positions and more than `u32::MAX` input rows.
    /// The error index counts successful insertions including duplicates.
    pub fn insert(&mut self, point: [f32; 3]) -> Result<u32, WeldError> {
        if self.count >= u32::MAX as usize {
            return Err(WeldError::TooManyPositions {
                count: self.count.saturating_add(1),
            });
        }
        if !point.iter().all(|x| x.is_finite()) {
            return Err(WeldError::NonFinitePosition { index: self.count });
        }
        let next = index(self.positions.len());
        let id = self
            .lookup
            .insert(point, next, |i| self.positions[i as usize], &mut 0);
        if id == next {
            self.positions.push(point);
        }
        self.count += 1;
        Ok(id)
    }

    /// Canonical positions in order of first occurrence.
    #[must_use]
    pub fn positions(&self) -> &[[f32; 3]] {
        &self.positions
    }

    /// Drop the lookup index and return the position table without copying.
    #[must_use]
    pub fn into_positions(self) -> Vec<[f32; 3]> {
        self.positions
    }
}

fn index(i: usize) -> u32 {
    u32::try_from(i).expect("position index fits u32")
}

// Return candidate visits so tests can bound work without timing assertions.
fn weld_counted(result: &mut WeldedPositions<'_>, tolerance: f32) -> usize {
    let mut lookup = Lookup::new(tolerance);
    let mut visits = 0;
    for (i, &point) in result.source.iter().enumerate() {
        let next = index(result.representatives.len());
        let id = if point.iter().all(|x| x.is_finite()) {
            lookup.insert(
                point,
                next,
                |id| result.source[result.representatives[id as usize] as usize],
                &mut visits,
            )
        } else {
            // Constructor only. Non-finite points occupy a row but never
            // become candidates in a later query.
            if let Lookup::Grid { links, .. } = &mut lookup {
                links.push(u32::MAX);
            }
            next
        };
        if id == next {
            result.representatives.push(index(i));
        }
        result.remap.push(id);
    }
    visits
}

#[derive(Debug)]
enum Lookup {
    Exact(HashMap<[u32; 3], u32>),
    Grid {
        cell: f64,
        squared: f64,
        heads: HashMap<[i32; 3], u32>,
        links: Vec<u32>,
    },
}
impl Lookup {
    fn new(tolerance: f32) -> Self {
        let radius = f64::from(tolerance);
        if radius == 0. {
            Self::Exact(HashMap::new())
        } else {
            Self::Grid {
                cell: 2. * radius,
                squared: radius * radius,
                heads: HashMap::new(),
                links: Vec::new(),
            }
        }
    }
    fn insert(
        &mut self,
        point: [f32; 3],
        next: u32,
        representative: impl Fn(u32) -> [f32; 3],
        visits: &mut usize,
    ) -> u32 {
        let (cell, squared, heads, links) = match self {
            Self::Exact(exact) => {
                let key = point.map(|x| if x == 0. { 0 } else { x.to_bits() });
                return *exact.entry(key).or_insert(next);
            }
            Self::Grid {
                cell,
                squared,
                heads,
                links,
            } => (*cell, *squared, heads, links),
        };
        // Only representatives enter the grid. Each cell links newest to oldest.
        let p = point.map(f64::from);
        let [(kx, xs), (ky, ys), (kz, zs)] = point.map(|x| grid_axis(x, cell));
        let mut found = None;
        for x in xs {
            for y in ys.clone() {
                for z in zs.clone() {
                    let mut cursor = heads.get(&[x, y, z]).copied();
                    while let Some(id) = cursor {
                        *visits += 1;
                        let q = representative(id).map(f64::from);
                        let dx = p[0] - q[0];
                        let dy = p[1] - q[1];
                        let dz = p[2] - q[2];
                        if dx * dx + dy * dy + dz * dz <= squared
                            && found.is_none_or(|best| id < best)
                        {
                            found = Some(id);
                        }
                        let link = links[id as usize];
                        cursor = (link != u32::MAX).then_some(link);
                    }
                }
            }
        }
        found.unwrap_or_else(|| {
            links.push(heads.insert([kx, ky, kz], next).unwrap_or(u32::MAX));
            next
        })
    }
}

// A query reaches half a cell either side. Truncation widens the cell
// containing zero but stays monotone. Beyond 2^26 cells even the spacing
// to the next smaller f32 exceeds the radius, so only equal coordinates
// can match. A separate bit-derived key keeps far outliers spread out.
fn grid_axis(axis: f32, cell: f64) -> (i32, core::ops::RangeInclusive<i32>) {
    let x = f64::from(axis) / cell;
    if x.abs() < 67_108_864.0 {
        #[expect(clippy::cast_possible_truncation, reason = "within 2^26 cells")]
        let keys = (x as i32, (x - 0.5) as i32..=(x + 0.5) as i32);
        keys
    } else {
        let bits = i32::try_from(axis.to_bits() & 0x3fff_ffff).expect("30 bits fit");
        let key = 0x0800_0000 + bits;
        (key, key..=key)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    use crate::{BuildParams, Mesh};

    #[test]
    fn streaming_matches_batch_welding_and_preserves_ids_after_failure() {
        let points = [
            [-0., 0., 0.],
            [0., 0., 0.],
            [1.5, 0., 0.],
            [0.75, 0., 0.],
            [f32::MAX; 3],
            [0.75, 0., 0.],
        ];
        for radius in [0., 0.75, 1., f32::MAX] {
            let batch = weld_positions(&points, radius).unwrap();
            let mut stream = PositionIndexer::new(radius).unwrap();
            for (i, &point) in points.iter().enumerate() {
                assert_eq!(
                    stream.insert([f32::NAN; 3]),
                    Err(WeldError::NonFinitePosition { index: i })
                );
                assert_eq!(stream.insert(point), Ok(batch.remap()[i]));
            }
            assert!(stream.positions()[0][0].is_sign_negative());
            assert!(batch.positions().eq(stream.into_positions()));
        }
        assert!(matches!(
            PositionIndexer::new(-1.),
            Err(WeldError::InvalidTolerance)
        ));
        let mut full = PositionIndexer::new(0.).unwrap();
        full.count = u32::MAX as usize;
        assert!(matches!(
            full.insert([0.; 3]),
            Err(WeldError::TooManyPositions { .. })
        ));
        assert!(full.positions().is_empty());
    }

    #[test]
    fn reject_invalid_inputs_before_welding() {
        for t in [-1.0, f32::NAN, f32::NEG_INFINITY, f32::INFINITY] {
            assert_eq!(
                weld_positions(&[], t).unwrap_err(),
                WeldError::InvalidTolerance
            );
        }
        assert_eq!(weld_positions(&[], 0.0).unwrap().positions().len(), 0);
        for x in [f32::NAN, f32::NEG_INFINITY, f32::INFINITY] {
            let points = [[0.; 3], [0., x, 0.], [x; 3]];
            for t in [0., 1.] {
                assert_eq!(
                    weld_positions(&points, t).unwrap_err(),
                    WeldError::NonFinitePosition { index: 1 }
                );
                let mesh = Mesh::from_indexed_triangles(
                    &points,
                    &[],
                    &BuildParams {
                        weld_tolerance: Some(t),
                    },
                )
                .unwrap();
                assert_eq!(mesh.vertices().count(), points.len());
            }
        }
    }

    #[test]
    fn exact_welding_retains_sign_and_distinguishes_tiny_offsets() {
        let points = [
            [-0., 0., 0.],
            [0., -0., 0.],
            [1.0e-25, 0., 0.],
            [f32::from_bits(1), 0., 0.],
        ];
        let weld = weld_positions(&points, -0.).unwrap();
        assert_eq!(weld.remap(), &[0, 0, 1, 2]);
        assert_eq!(weld.representatives(), &[0, 2, 3]);
        assert_eq!(
            weld.positions().next().unwrap()[0].to_bits(),
            (-0.0_f32).to_bits()
        );
        let mesh = Mesh::from_indexed_triangles(
            &points,
            &[[0, 2, 3]],
            &BuildParams {
                weld_tolerance: Some(0.),
            },
        )
        .unwrap();
        assert_eq!(mesh.vertices().count(), 3);
    }

    #[test]
    fn inclusive_radius_survives_squared_underflow_and_overflow() {
        for t in [f32::from_bits(1), 1.0e-25, 1., 1.0e30, f32::MAX] {
            let points = [[0.; 3], [t, 0., 0.], [t, t, 0.]];
            assert_eq!(weld_positions(&points, t).unwrap().remap(), &[0, 0, 1]);
        }
        let extremes = [[-f32::MAX; 3], [f32::MAX; 3]];
        assert_eq!(
            weld_positions(&extremes, f32::MAX).unwrap().remap(),
            &[0, 1]
        );
    }

    #[test]
    fn earliest_match_wins_across_cells_and_within_one_chain() {
        // Point 2 is closer to point 1. Point 3 is in range only of point 2,
        // which was never a representative.
        for start in [0., 0.75, -2.25] {
            let points = [
                [start, 0., 0.],
                [start + 1.5, 0., 0.],
                [start + 1., 0., 0.],
                [start + 1., 1., 0.],
            ];
            let weld = weld_positions(&points, 1.).unwrap();
            assert_eq!(weld.remap(), &[0, 1, 0, 2]);
            assert_eq!(weld.representatives(), &[0, 1, 3]);
        }
    }

    #[test]
    fn unused_position_can_represent_a_triangle_vertex() {
        let points = [[0.; 3], [0.25, 0., 0.], [1., 0., 0.], [0., 1., 0.]];
        let weld = weld_positions(&points, 0.25).unwrap();
        assert_eq!(weld.remap(), &[0, 0, 1, 2]);
        let mesh = Mesh::from_indexed_triangles(
            &points,
            &[[1, 2, 3]],
            &BuildParams {
                weld_tolerance: Some(0.25),
            },
        )
        .unwrap();
        assert!(
            mesh.vertices()
                .map(|v| *mesh.vertex_position(v).unwrap())
                .eq(weld.positions()),
            "construction preserves representative order"
        );
    }

    /// First-match linear weld, kept as the oracle for the grid.
    fn weld_positions_linear(positions: &[[f32; 3]], tol: f32) -> (Vec<[f32; 3]>, Vec<u32>) {
        let tol_sq = f64::from(tol) * f64::from(tol);
        let mut canonical = Vec::<[f32; 3]>::new();
        let mut remap = Vec::new();
        for position in positions {
            let found = canonical.iter().position(|candidate| {
                let dx = f64::from(position[0]) - f64::from(candidate[0]);
                let dy = f64::from(position[1]) - f64::from(candidate[1]);
                let dz = f64::from(position[2]) - f64::from(candidate[2]);
                dx * dx + dy * dy + dz * dz <= tol_sq
            });
            if let Some(index) = found {
                remap.push(u32::try_from(index).expect("fits"));
            } else {
                remap.push(u32::try_from(canonical.len()).expect("fits"));
                canonical.push(*position);
            }
        }
        (canonical, remap)
    }

    #[test]
    fn a_far_outlier_does_not_collapse_the_weld_grid() {
        // A dense lattice plus one far vertex: the grid must still visit a
        // bounded number of candidates per query.
        let mut positions = Vec::new();
        for x in 0..20 {
            for y in 0..20 {
                for z in 0..20 {
                    positions.push([x as f32 * 0.01, y as f32 * 0.01, z as f32 * 0.01]);
                }
            }
        }
        positions.push([1.0e30, 0.0, 0.0]);
        positions.push([1.0e30, 0.0, 0.0]);
        for tol in [1.0e-30, 1.0e-6, 0.004] {
            let mut weld = WeldedPositions {
                source: &positions,
                remap: Vec::new(),
                representatives: Vec::new(),
            };
            let visits = weld_counted(&mut weld, tol);
            let canonical = weld.representatives();
            let remap = weld.remap();
            assert_eq!(canonical.len(), positions.len() - 1, "tolerance {tol}");
            assert_eq!(remap[positions.len() - 1], remap[positions.len() - 2]);
            // At most one lattice point per cell here, so each query visits
            // at most its 8 overlapping cells; a collapsed grid would visit
            // every earlier point (tens of millions).
            assert!(
                visits <= 8 * positions.len(),
                "tolerance {tol}: {visits} candidate visits"
            );
            let (linear_canonical, linear_remap) = weld_positions_linear(&positions, tol);
            assert_eq!(remap, linear_remap);
            assert_eq!(canonical.len(), linear_canonical.len());
        }
    }

    #[test]
    fn grid_weld_matches_linear_first_match_weld() {
        let mut state = 0x2545_f491_u32;
        let mut next = move || {
            state ^= state << 13;
            state ^= state >> 17;
            state ^= state << 5;
            state
        };
        let specials = [
            0.0,
            -0.0,
            f32::MIN_POSITIVE,
            1.0e-40,
            -1.0e-40,
            1.0e30,
            -3.5,
            3.0e38,
            -1.0e20,
            16_777_216.0,
            16_777_218.0,
        ];
        for tol in [0.0, 1.0e-30, 1.0e-6, 0.05, 0.3, 1.0, 1.0e20, 1.0e25] {
            let mut positions = Vec::new();
            for _ in 0..600 {
                let mut position = [0.0_f32; 3];
                for axis in &mut position {
                    let bits = next();
                    *axis = match bits % 8 {
                        0 => specials[(bits >> 8) as usize % specials.len()],
                        // Coarse lattice values sit exactly on cell and
                        // tolerance boundaries.
                        1..=3 => ((bits >> 8) % 7) as f32 * 0.05 - 0.15,
                        // Values straddling the grid limit, where keys
                        // switch from cells to bits.
                        4 => {
                            let limit = (2.0_f32 * tol) * 67_108_864.0;
                            let ulps = ((bits >> 8) % 9) as f32 - 4.0;
                            limit * (1.0 + ulps * f32::EPSILON)
                        }
                        _ => ((bits >> 8) % 4096) as f32 / 4096.0 - 0.5,
                    };
                }
                positions.push(position);
                // Re-emit a nearby copy to force matches.
                if next() % 3 == 0 {
                    let jitter = tol * 0.5 * ((next() % 3) as f32 - 1.0);
                    positions.push(position.map(|axis| axis + jitter));
                }
            }
            let grid = weld_positions(&positions, tol).unwrap();
            let grid_canonical: Vec<_> = grid.positions().collect();
            let grid_remap = grid.remap();
            let (linear_canonical, linear_remap) = weld_positions_linear(&positions, tol);
            assert_eq!(grid_remap, linear_remap, "tolerance {tol}");
            assert_eq!(
                grid_canonical
                    .iter()
                    .flatten()
                    .map(|a| a.to_bits())
                    .collect::<Vec<_>>(),
                linear_canonical
                    .iter()
                    .flatten()
                    .map(|a| a.to_bits())
                    .collect::<Vec<_>>(),
                "tolerance {tol}"
            );
        }
    }
}
