// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use exedra_math::{cross, dot, norm, scale, sub};

mod contact;
mod index;
mod metric;
pub use index::{
    DirectedDeviation, PlacedSurface, PolygonIntersection, PolygonIntersections,
    PolygonRemovalPreview, PolygonSurface, PolygonSurfaceError, ShellContact, ShellError,
    ShellInspection, ShellOrientation, SurfaceDeviation, SurfaceIndex, SurfaceIntersections,
    TriangleIntersection, inspect_indexed_shell, orient_indexed_shell,
};

type Point = [f64; 3];
type Triangle = [Point; 3];

/// Smallest triangle feature supporting a witness in the computed solution.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum TriangleSupport {
    /// Local corner 0, 1 or 2.
    Vertex(usize),
    /// Open edge from local corner `i` to `(i + 1) % 3`.
    Edge(usize),
    /// Relative interior of the triangle.
    Face,
}

/// One end of a measured surface gap, in the supplied coordinate frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SurfaceWitness {
    /// Zero-based triangle row in this operand, valid for this input revision.
    pub triangle: usize,
    /// Position in input units, rounded to f64.
    pub point: [f64; 3],
    /// Interpolation weights in the input triangle's corner order.
    pub barycentric: [f64; 3],
    /// Supporting local feature of this triangle.
    pub support: TriangleSupport,
}

/// Relationship of the selected triangle pair, independent of modeling tolerance.
#[derive(Clone, Copy, Debug, Eq, PartialEq, Ord, PartialOrd)]
pub enum TriangleRelation {
    /// The closed triangles are disjoint.
    Separated,
    /// The triangles meet, but their relative interiors do not.
    Touching,
    /// Noncoplanar triangles share a segment through both relative interiors.
    Crossing,
    /// Coplanar triangles share positive area.
    CoplanarOverlap,
}

/// One closest pair from a completed triangle search.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SurfaceDistance {
    /// Unsigned Euclidean separation in input units. Exactly zero for contact.
    pub distance: f64,
    /// Witness on the first input.
    pub first: SurfaceWitness,
    /// Witness on the second input.
    pub second: SurfaceWitness,
    /// Relation of just the selected pair. Other pairs may differ.
    pub relation: TriangleRelation,
    /// Number of triangle pairs examined, including ties.
    pub pairs_examined: usize,
}

/// Which input to [`surface_distance`] needs attention.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SurfaceSide {
    /// First triangle slice.
    First,
    /// Second triangle slice.
    Second,
}

/// Refusal of a surface measurement. No partial result is published.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
#[non_exhaustive]
pub enum SurfaceDistanceError {
    /// An empty surface has no witness.
    Empty(SurfaceSide),
    /// The full Cartesian product would exceed the requested budget.
    PairLimit {
        /// Pair count needed for a complete search.
        required: u128,
    },
    /// An indexed search reached its pair budget with work remaining.
    SearchLimit {
        /// Number of pair tests performed. For [`SurfaceIndex::sampled_deviation`],
        /// each test compares one sample and one target triangle.
        examined: usize,
    },
    /// Nonfinite placement, zero or nonfinite determinant, or out-of-range world bounds.
    InvalidPlacement,
    /// A corner is nonfinite or outside the coordinate envelope.
    InvalidCorner {
        /// Affected input.
        side: SurfaceSide,
        /// Triangle row.
        triangle: usize,
        /// Local corner.
        corner: usize,
    },
    /// A triangle has coincident or collinear vertices.
    Degenerate {
        /// Affected input.
        side: SurfaceSide,
        /// Triangle row.
        triangle: usize,
    },
    /// The triangle is too small or thin for this construction.
    IllConditioned {
        /// Affected input.
        side: SurfaceSide,
        /// Triangle row.
        triangle: usize,
    },
    /// Rounded witness construction failed consistency checks.
    Unresolved {
        /// Row in the first input.
        first: usize,
        /// Row in the second input.
        second: usize,
    },
}

impl core::fmt::Display for SurfaceDistanceError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::Empty(side) => write!(f, "{side:?} surface is empty"),
            Self::PairLimit { required } => {
                write!(f, "surface distance requires {required} triangle pairs")
            }
            Self::SearchLimit { examined } => {
                write!(f, "surface search incomplete after {examined} pair tests")
            }
            Self::InvalidPlacement => f.write_str("invalid surface placement or world bounds"),
            Self::InvalidCorner {
                side,
                triangle,
                corner,
            } => write!(
                f,
                "{side:?} surface triangle {triangle} corner {corner} exceeds coordinate limits"
            ),
            Self::Degenerate { side, triangle } => {
                write!(f, "{side:?} surface triangle {triangle} is degenerate")
            }
            Self::IllConditioned { side, triangle } => write!(
                f,
                "{side:?} surface triangle {triangle} is too small or thin"
            ),
            Self::Unresolved { first, second } => write!(
                f,
                "cannot resolve surface witnesses for triangle rows {first} and {second}"
            ),
        }
    }
}
impl core::error::Error for SurfaceDistanceError {}

/// Measures the closest points between two nonempty slices of closed triangles.
///
/// Supply both surfaces in one Cartesian frame and unit. For a single pair,
/// call `surface_distance(&[a], &[b], 1)`. Open patches, duplicate rows and
/// either winding are supported. No adjacency is excluded. The result measures
/// surfaces only. It cannot establish solid containment or penetration depth.
///
/// The search tests every row pair with constant scratch and no heap allocation.
/// The pair budget is checked before geometry validation. Contact decisions use
/// exact orientation signs on the supplied coordinates. Witness construction
/// and positive distances use rounded f64 arithmetic without a certified error
/// bound. Apply application tolerances separately. Recenter poorly resolved
/// geometry before measurement where possible. Contact witnesses share one
/// rounded position. Their weights reconstruct that point up to rounding.
///
/// Ties use computed distances. At zero, positive-area overlap precedes
/// crossing, then touching. Remaining ties take the first pair in row-major
/// order with the lexicographically smaller input slice first. Within a pair
/// the first minimum in fixed local feature order wins. Swapping inputs
/// swaps witnesses. Reordering rows or corners can change the chosen minimum.
///
/// # Errors
///
/// Returns [`SurfaceDistanceError`] on empty inputs, excess work, invalid or
/// degenerate triangles, or unresolved arithmetic. Coordinate magnitudes must
/// be at most 1e50, the longest edge at least 1e-50, and the smallest altitude
/// greater than 1e-10 times that edge. Disjoint pairs with a computed gap no
/// larger than `8 * f64::EPSILON` times the largest absolute coordinate in
/// that pair are refused as unresolved, never reported as touching. Precision
/// checks cannot identify all poorly conditioned configurations. A failure
/// invalidates the whole query.
///
/// ```
/// use exedra_mesh_ops::measure::{surface_distance, SurfaceDistanceError, TriangleRelation};
/// let lower = [[[0., 0., 0.], [4., 0., 0.], [0., 4., 0.]]];
/// let upper = [[[1., 1., 0.25], [2., 1., 0.25], [1., 2., 0.25]]];
/// assert_eq!(surface_distance(&lower, &upper, 0),
///     Err(SurfaceDistanceError::PairLimit { required: 1 }));
/// let result = surface_distance(&lower, &upper, 1)?;
/// assert_eq!(result.relation, TriangleRelation::Separated);
/// assert_eq!(result.distance, 0.25);
/// for (surface, witness) in [(&lower, result.first), (&upper, result.second)] {
///     let row = surface[witness.triangle];
///     for axis in 0..3 {
///         let x: f64 = (0..3).map(|i| row[i][axis] * witness.barycentric[i]).sum();
///         assert!((x - witness.point[axis]).abs() < 1e-14);
///     }
/// }
/// # Ok::<(), SurfaceDistanceError>(())
/// ```
pub fn surface_distance(
    first: &[[[f64; 3]; 3]],
    second: &[[[f64; 3]; 3]],
    max_pairs: usize,
) -> Result<SurfaceDistance, SurfaceDistanceError> {
    if first.is_empty() {
        return Err(SurfaceDistanceError::Empty(SurfaceSide::First));
    }
    if second.is_empty() {
        return Err(SurfaceDistanceError::Empty(SurfaceSide::Second));
    }
    let required = first.len() as u128 * second.len() as u128;
    if required > max_pairs as u128 {
        return Err(SurfaceDistanceError::PairLimit { required });
    }
    validate(first, SurfaceSide::First)?;
    validate(second, SurfaceSide::Second)?;
    let swapped = first > second;
    let (a, b) = if swapped {
        (second, first)
    } else {
        (first, second)
    };
    let mut search = Closest::default();
    for (i, ta) in a.iter().enumerate() {
        for (j, tb) in b.iter().enumerate() {
            search.test(i, ta, j, tb, swapped)?;
        }
    }
    Ok(search.finish(swapped))
}

// Compare in canonical input order so visiting spatial neighbors first
// cannot change which tied source pair wins.
#[derive(Default)]
struct Closest {
    best: Option<SurfaceDistance>,
    examined: usize,
}

impl Closest {
    fn test(
        &mut self,
        i: usize,
        a: &Triangle,
        j: usize,
        b: &Triangle,
        swapped: bool,
    ) -> Result<(), SurfaceDistanceError> {
        let (mut first, mut second, relation, distance) = metric::pair(a, b).ok_or_else(|| {
            let (first, second) = if swapped { (j, i) } else { (i, j) };
            SurfaceDistanceError::Unresolved { first, second }
        })?;
        self.examined += 1;
        if self.best.as_ref().is_none_or(|old| {
            distance < old.distance
                || (distance == old.distance
                    && (relation > old.relation
                        || (relation == old.relation
                            && (i, j) < (old.first.triangle, old.second.triangle))))
        }) {
            first.triangle = i;
            second.triangle = j;
            self.best = Some(SurfaceDistance {
                first,
                second,
                relation,
                distance,
                pairs_examined: 0,
            });
        }
        Ok(())
    }

    fn finish(self, swapped: bool) -> SurfaceDistance {
        let mut best = self.best.expect("both inputs are nonempty");
        best.pairs_examined = self.examined;
        if swapped {
            core::mem::swap(&mut best.first, &mut best.second);
        }
        best
    }
}

fn normal(t: &Triangle) -> Point {
    cross(sub(t[1], t[0]), sub(t[2], t[0]))
}

fn validate(surface: &[Triangle], side: SurfaceSide) -> Result<(), SurfaceDistanceError> {
    for (triangle, t) in surface.iter().enumerate() {
        validate_triangle(t, side, triangle)?;
    }
    Ok(())
}

fn validate_triangle(
    t: &Triangle,
    side: SurfaceSide,
    triangle: usize,
) -> Result<(), SurfaceDistanceError> {
    use SurfaceDistanceError as Error;
    for (corner, p) in t.iter().enumerate() {
        if p.iter().any(|x| !x.is_finite() || x.abs() > 1e50) {
            return Err(Error::InvalidCorner {
                side,
                triangle,
                corner,
            });
        }
    }
    if crate::triangle::collinear(t[0], t[1], t[2]) {
        return Err(Error::Degenerate { side, triangle });
    }
    let longest = (0..3)
        .map(|i| norm(sub(t[i], t[(i + 1) % 3])))
        .fold(0.0, f64::max);
    if longest < 1e-50 || norm(normal(t)) <= 1e-10 * longest * longest {
        return Err(Error::IllConditioned { side, triangle });
    }
    Ok(())
}

#[cfg(test)]
mod tests;
