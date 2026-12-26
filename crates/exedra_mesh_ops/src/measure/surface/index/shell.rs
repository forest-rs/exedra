// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::{Counts, PolygonSurface, PolygonSurfaceError, TriangleRelation, contact};
use crate::measure::Sum;
use alloc::vec::Vec;
use exedra_math::{cross, dot, sub};
use exedra_mesh::{
    IndexedEdgeKind, PartitionError, PartitionIndices, PrepareParams, PreparedTriangle,
    SourceCorner, WindingConflict, inspect_indexed_edges,
};

/// Outward winding proposal for one shell in right-handed local coordinates.
#[derive(Clone, Debug, PartialEq)]
#[non_exhaustive]
pub struct ShellOrientation {
    /// Original face offsets in ascending order. Reverse each suffix after corner zero once.
    pub flipped_faces: Vec<usize>,
    /// Estimated enclosed volume after the proposed reversals, in cubed input units.
    pub volume: f64,
    /// Whether the minimum relative repair would have faced inward.
    pub complemented: bool,
    /// Number of triangle pairs from distinct faces examined after box pruning.
    pub pairs_examined: usize,
}

/// A contact outside the shared source vertices and edges of two faces.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ShellContact {
    /// Triangle pieces with original face and local corner offsets.
    pub pieces: [PreparedTriangle; 2],
    /// Crossing, positive-area overlap or unexpected point or segment contact.
    pub relation: TriangleRelation,
}

/// Completed inspection of a single closed polygon shell.
#[derive(Clone, Debug, PartialEq)]
pub enum ShellInspection {
    /// No unexpected contacts. An empty reversal list means outward winding.
    Oriented(ShellOrientation),
    /// Contacts prevent a reliable orientation or enclosed volume estimate.
    /// Counts refer to triangle pairs. A polygon pair can contribute several.
    Contacts {
        /// Noncoplanar interior crossings.
        crossings: usize,
        /// Positive-area coplanar overlaps.
        coplanar_overlaps: usize,
        /// Other contacts outside shared source features, including T-junctions.
        touches: usize,
        /// Pairs from distinct faces tested after bounding-box rejection.
        pairs_examined: usize,
        /// Bounded examples in lexicographic preparation-row order.
        examples: Vec<ShellContact>,
    },
}

impl ShellInspection {
    pub(crate) fn require_orientation(self) -> Result<ShellOrientation, ShellError> {
        match self {
            Self::Oriented(orientation) => Ok(orientation),
            Self::Contacts { examples, .. } => {
                let ShellContact { pieces, relation } = examples[0];
                Err(ShellError::Contact { pieces, relation })
            }
        }
    }
}

/// Why an outward winding could not be proposed.
#[derive(Clone, Copy, Debug, PartialEq)]
#[non_exhaustive]
pub enum ShellError {
    /// Invalid source vertex reference.
    Index(PartitionError),
    /// A face has fewer than three corners.
    ShortFace(usize),
    /// First edge without exactly two distinct incident faces.
    Edge {
        /// First outgoing source corner on this edge.
        source: SourceCorner,
        /// Classification in original index space.
        kind: IndexedEdgeKind,
    },
    /// A source vertex joins more than one fan.
    SplitVertex(u32),
    /// Expected exactly one connected component. Empty input has zero.
    Components(usize),
    /// The two-use edge constraints contradict one another.
    Winding(WindingConflict),
    /// Polygon preparation, index construction or contact search failed.
    Surface(PolygonSurfaceError),
    /// Two faces meet outside their shared source vertices or edges.
    Contact {
        /// First offending pair in preparation order.
        pieces: [PreparedTriangle; 2],
        /// Includes point and edge contacts outside the shared topology.
        relation: TriangleRelation,
    },
    /// Absolute signed volume was too small to choose a direction.
    UncertainVolume {
        /// Estimate after minimum relative repair.
        signed: f64,
        /// Inclusive rejection threshold in cubed coordinate units.
        threshold: f64,
    },
}

impl core::fmt::Display for ShellError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::Index(e) => e.fmt(f),
            Self::ShortFace(i) => write!(f, "face {i} has fewer than three corners"),
            Self::Edge { source, kind } => write!(
                f,
                "{kind:?} edge at face {} corner {}",
                source.face, source.corner
            ),
            Self::SplitVertex(v) => write!(f, "vertex {v} joins disconnected fans"),
            Self::Components(n) => write!(f, "expected one shell, found {n} components"),
            Self::Winding(e) => e.fmt(f),
            Self::Surface(e) => e.fmt(f),
            Self::Contact { pieces, relation } => write!(
                f,
                "unexpected {relation:?} between faces {} and {}",
                pieces[0].face, pieces[1].face
            ),
            Self::UncertainVolume { signed, threshold } => {
                write!(f, "signed volume {signed} is within {threshold} of zero")
            }
        }
    }
}
impl core::error::Error for ShellError {}

/// Propose outward face reversals for a single, closed polygon shell.
///
/// Uses the supplied position indices literally. A split seam needs an explicit
/// connectivity decision before this call. No welding, cleanup, projection,
/// scene handedness conversion or placement transform is applied. For a cavity
/// or a left-handed convention the caller may need the complementary selection.
/// Apply the final permutation to all corresponding corner streams together.
///
/// The edge survey solves relative winding. Strict polygon preparation and a
/// spatial search then check contacts between distinct faces, including
/// overlaps, point contacts and T-junctions outside shared source features.
/// `max_pairs` limits triangle pairs with overlapping boxes across faces.
/// A compensated signed volume selects between the two possible windings.
/// The numerical guard is a conservative heuristic, not a precision certificate.
///
/// ```
/// use exedra_mesh_ops::measure::orient_indexed_shell;
/// let points = [[0.,0.,0.], [1.,0.,0.], [0.,1.,0.], [0.,0.,1.]];
/// let faces = [[0_i32,1,2], [0,1,3], [0,3,2], [1,2,3]];
/// let plan = orient_indexed_shell(&points, &faces, 6)?;
/// assert_eq!(plan.flipped_faces, [0]);
/// # Ok::<(), Box<dyn core::error::Error>>(())
/// ```
///
/// # Errors
///
/// Refuses invalid or ambiguous topology, geometry rejected by default
/// [`PrepareParams`], unsupported contacts and incomplete searches.
/// Refuses a volume magnitude at or below 64 times f64 epsilon times
/// triangle count times the cube of the longest bounding box extent.
pub fn orient_indexed_shell<'a, I: Copy + Into<i64> + 'a, F: AsRef<[I]> + ?Sized + 'a>(
    positions: &[[f32; 3]],
    loops: impl IntoIterator<Item = &'a F>,
    max_pairs: usize,
) -> Result<ShellOrientation, ShellError> {
    inspect_indexed_shell(positions, loops, max_pairs, 1)?.require_orientation()
}

/// Check contacts and winding on a single closed indexed shell.
///
/// Uses [`orient_indexed_shell`]'s geometry, topology and volume rules.
/// Counts all unexpected contacts in one spatial search. Set `max_examples`
/// to zero for counts alone. No corner permutation is applied.
///
/// # Errors
///
/// Reports the same refusals as [`orient_indexed_shell`] except that
/// contacts are returned as [`ShellInspection::Contacts`]. Exceeding
/// `max_pairs` yields no partial counts or orientation.
pub fn inspect_indexed_shell<'a, I: Copy + Into<i64> + 'a, F: AsRef<[I]> + ?Sized + 'a>(
    positions: &[[f32; 3]],
    loops: impl IntoIterator<Item = &'a F>,
    max_pairs: usize,
    max_examples: usize,
) -> Result<ShellInspection, ShellError> {
    let faces: Vec<_> = loops.into_iter().map(AsRef::as_ref).collect();
    let edges = inspect_indexed_edges(&faces, PartitionIndices::Original(positions.len()))
        .map_err(ShellError::Index)?;
    if let Some(&i) = edges.short_faces().first() {
        return Err(ShellError::ShortFace(i));
    }
    for edge in edges.edges() {
        if !matches!(
            edge.kind,
            IndexedEdgeKind::Opposite | IndexedEdgeKind::SameDirection
        ) {
            return Err(ShellError::Edge {
                source: edge.uses[0].source,
                kind: edge.kind,
            });
        }
    }
    for v in edges.vertex_fans().vertices() {
        if v.fans().len() != 1 {
            return Err(ShellError::SplitVertex(v.label));
        }
    }
    let patches = edges.winding_patches();
    drop(edges);
    let mut patches = patches.patches();
    if patches.len() != 1 {
        return Err(ShellError::Components(patches.len()));
    }
    let patch = patches.next().expect("one patch");
    let flips = patch.flipped_faces.map_err(ShellError::Winding)?;
    let surface = PolygonSurface::from_faces(positions, &faces, &PrepareParams::default())
        .map_err(ShellError::Surface)?;
    let counts = check_contacts(&surface, &faces, max_pairs, max_examples)?;
    if counts.touches + counts.crossings + counts.coplanar_overlaps != 0 {
        let rows = &surface.preparation().triangles;
        return Ok(ShellInspection::Contacts {
            touches: counts.touches,
            crossings: counts.crossings,
            coplanar_overlaps: counts.coplanar_overlaps,
            pairs_examined: counts.pairs_examined,
            examples: counts
                .examples
                .into_sorted_vec()
                .into_iter()
                .map(|hit| ShellContact {
                    pieces: [rows[hit.first], rows[hit.second]],
                    relation: hit.relation,
                })
                .collect(),
        });
    }
    let bounds = surface.index.nodes[0].bounds;
    let extent = sub(bounds.hi, bounds.lo).into_iter().fold(0., f64::max);
    let mut volume = Sum::default();
    let mut reverse = flips.iter().copied().peekable();
    for (row, t) in surface
        .preparation()
        .triangles
        .iter()
        .zip(surface.index.triangles.iter())
    {
        while reverse.peek().is_some_and(|&f| f < row.face) {
            reverse.next();
        }
        let [a, b, c] = t.map(|p| sub(p, bounds.lo));
        let term = dot(a, cross(b, c));
        volume.add(if reverse.peek() == Some(&row.face) {
            -term
        } else {
            term
        });
    }
    let signed = volume.total() / 6.;
    let threshold =
        64. * f64::EPSILON * (surface.index.triangles.len() as f64) * extent * extent * extent;
    if signed.abs() <= threshold {
        return Err(ShellError::UncertainVolume { signed, threshold });
    }
    let complemented = signed < 0.;
    let mut flips = flips.iter().copied().peekable();
    let flipped_faces = (0..faces.len())
        .filter(|f| flips.next_if_eq(f).is_some() != complemented)
        .collect();
    Ok(ShellInspection::Oriented(ShellOrientation {
        flipped_faces,
        volume: signed.abs(),
        complemented,
        pairs_examined: counts.pairs_examined,
    }))
}

fn check_contacts<I: Copy + Into<i64>>(
    surface: &PolygonSurface,
    faces: &[&[I]],
    max_pairs: usize,
    max_examples: usize,
) -> Result<Counts, ShellError> {
    let rows = &surface.preparation().triangles;
    let mut work = Counts::default();
    surface
        .index
        .overlaps(|i, j, a, b| {
            if rows[i].face == rows[j].face {
                return Ok(());
            }
            work.charge(max_pairs)?;
            let Some((relation, segment)) = contact::extent(a, b) else {
                return Ok(());
            };
            let pieces = [rows[i], rows[j]];
            if relation == TriangleRelation::Touching && shared_contact(faces, pieces, segment) {
                return Ok(());
            }
            work.record(i, j, relation, max_examples);
            Ok(())
        })
        .map_err(|cause| {
            ShellError::Surface(PolygonSurfaceError::Surface {
                source: None,
                cause,
            })
        })?;
    Ok(work)
}

// A common point accounts for a point contact. A common segment must
// be an actual boundary edge on both polygons, never a generated diagonal.
fn shared_contact<I: Copy + Into<i64>>(
    faces: &[&[I]],
    pieces: [PreparedTriangle; 2],
    segment: bool,
) -> bool {
    let [a, b] = pieces.map(|t| t.corners.map(|c| faces[t.face][c].into()));
    if !segment {
        return a.iter().any(|v| b.contains(v));
    }
    let boundary = |p: PreparedTriangle, i: usize| {
        let distance = p.corners[i].abs_diff(p.corners[(i + 1) % 3]);
        distance == 1 || distance == faces[p.face].len() - 1
    };
    (0..3).any(|i| {
        boundary(pieces[0], i)
            && (0..3).any(|j| {
                let edge = [b[j], b[(j + 1) % 3]];
                boundary(pieces[1], j) && edge.contains(&a[i]) && edge.contains(&a[(i + 1) % 3])
            })
    })
}

#[cfg(test)]
mod tests;
