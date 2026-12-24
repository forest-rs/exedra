// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Endpoint reduction of indexed triangle surfaces with source correspondence.

use alloc::{vec, vec::Vec};
use core::fmt;
use exedra_math::{cross, dot, norm, promote, sub};
use exedra_mesh::{IndexedEdgeKind, PartitionError, PartitionIndices, inspect_indexed_edges};

use crate::measure::{SurfaceDistanceError, SurfaceIndex, TriangleRelation};

mod collapse;
mod uv;
use crate::uv::quality::UvQualityIssue;
use collapse::reduce;
pub use uv::{ProtectedUv, UvQualityConstraint};

/// Constraints on reduction of one triangle buffer.
#[derive(Clone, Debug)]
#[non_exhaustive]
pub struct SimplifyOptions<'a> {
    /// Desired maximum triangle count. Zero requests all admissible collapses.
    pub target_triangles: usize,
    /// Input vertices forbidden as either endpoint. Include both endpoints
    /// of creases and seams in attributes outside the protected UV maps.
    pub locked_vertices: &'a [u32],
    /// Optional label per triangle. All vertices along interfaces are locked.
    pub triangle_regions: Option<&'a [u32]>,
    /// Preserve chart seams and the sign of each surviving UV triangle in all
    /// supplied maps. Initially mirrored triangles are allowed. This local
    /// check cannot prevent global chart overlap or excessive stretch.
    /// Defaults to no UV constraints.
    pub protected_uvs: &'a [ProtectedUv<'a>],
    /// Optional absolute quality bounds for selected protected maps. Each
    /// constraint applies to the input and every surviving triangle. An empty
    /// slice (the default) retains the seam and orientation checks alone.
    pub uv_quality: &'a [UvQualityConstraint],
    /// Inclusive limit in object units on the accumulated path length of any
    /// source vertex through successive collapses. Defaults to infinity.
    /// This is a rounded travel budget, not a certified surface error.
    pub max_displacement: f64,
    /// Set a triangle pair budget for a final [`SurfaceIndex::interior_intersections`]
    /// check, refusing the result on any crossing or coplanar overlap. Pre-existing
    /// intersections are included. Defaults to no global check.
    pub max_intersection_pairs: Option<usize>,
}

impl SimplifyOptions<'_> {
    /// Preserve open boundaries and use local link and orientation checks.
    #[must_use]
    pub const fn new(target_triangles: usize) -> Self {
        Self {
            target_triangles,
            locked_vertices: &[],
            triangle_regions: None,
            protected_uvs: &[],
            uv_quality: &[],
            max_displacement: f64::INFINITY,
            max_intersection_pairs: None,
        }
    }
}

/// The first proposed surviving triangle to fail a quality check.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct UvQualityRejection {
    /// Offset in the protected maps.
    pub set: usize,
    /// Original triangle that would have changed.
    pub face: usize,
    /// Proposed samples as flat offsets into the input corner stream. Use
    /// these to gather both position indices and independent UV indices.
    pub source_corners: [usize; 3],
    /// Failed measurement or limit.
    pub issue: UvQualityIssue,
}

/// Work and constraints encountered in successive independent batches.
/// Rejections count directed attempts and can include the same edge in later passes.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[non_exhaustive]
pub struct SimplifyStats {
    /// Candidate batches built, including a final unsuccessful pass if any.
    pub passes: usize,
    /// Accepted contractions. Each removes two triangles.
    pub collapses: usize,
    /// Distinct boundary, seam or explicitly protected source vertices.
    pub locked_vertices: usize,
    /// Attempts exceeding the travel budget.
    pub displacement_rejections: usize,
    /// Attempts that would change topology or duplicate a triangle.
    pub link_rejections: usize,
    /// Attempts that would collapse or turn a surviving triangle.
    pub orientation_rejections: usize,
    /// Attempts that would collapse or reverse a protected texture triangle.
    pub uv_rejections: usize,
    /// Attempts exceeding a protected map's quality bounds after passing orientation checks.
    pub uv_quality_rejections: usize,
    /// First rejected quality candidate, for remeasurement against the source.
    pub first_uv_quality_rejection: Option<UvQualityRejection>,
    /// Largest accumulated source vertex travel, in object units.
    pub max_displacement: f64,
}

/// A reduced index buffer with independent point, face and corner provenance.
#[derive(Clone, Debug, PartialEq)]
#[non_exhaustive]
pub struct SimplifiedTriangles {
    /// Output triangles indexing the original position and point attribute tables.
    pub triangles: Vec<[u32; 3]>,
    /// Original face per surviving row, in ascending order. Use to gather
    /// material labels. A surviving triangle can cover a different area.
    pub source_faces: Vec<usize>,
    /// Flat input corner offsets for each output triangle, in output order.
    /// Unchanged corners retain their source. A changed corner samples the
    /// destination vertex on an incident input face, possibly a removed one.
    /// Split or lock discontinuities before gathering corner attributes.
    pub source_corners: Vec<[usize; 3]>,
    /// Reduction progress and rejection counts.
    pub stats: SimplifyStats,
}

/// Refused input or global geometry check. No partial reduction is returned.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum SimplifyError {
    /// An invalid index, before conversion to unsigned rows.
    Index(PartitionError),
    /// A referenced point has a nonfinite coordinate.
    NonFiniteVertex(u32),
    /// Source triangle has repeated, collinear or poorly conditioned corners.
    Degenerate(usize),
    /// Out-of-range or unused lock.
    UnreferencedLock(u32),
    /// Region count must equal the triangle count.
    RegionCount {
        /// Number of source triangles.
        expected: usize,
        /// Number of supplied labels.
        actual: usize,
    },
    /// Displacement limit is negative or NaN.
    InvalidDisplacement,
    /// Inconsistent winding or more than two uses of an edge.
    Edge {
        /// Source endpoints in ascending order.
        endpoints: [u32; 2],
        /// Offending incidence.
        kind: IndexedEdgeKind,
    },
    /// Oppositely wound copies of the same triangle.
    Duplicate([usize; 2]),
    /// Vertex has more than one incident fan.
    DisconnectedFans(u32),
    /// A protected coordinate or corner index stream has the wrong length.
    UvCount {
        /// Offset in the protected maps.
        set: usize,
        /// Required row count.
        expected: usize,
        /// Supplied row count.
        actual: usize,
    },
    /// An indexed texture coordinate does not exist.
    UvIndex {
        /// Offset in the protected maps.
        set: usize,
        /// Original triangle and local corner.
        source: exedra_mesh::SourceCorner,
        /// Original signed or unsigned value.
        index: i64,
    },
    /// A referenced texture coordinate is nonfinite.
    NonFiniteUv {
        /// Offset in the protected maps.
        set: usize,
        /// Original triangle and local corner.
        source: exedra_mesh::SourceCorner,
    },
    /// A source texture triangle has no orientation to preserve.
    DegenerateUv {
        /// Offset in the protected maps.
        set: usize,
        /// Original triangle.
        face: usize,
    },
    /// A constraint names an absent map or has invalid bounds.
    InvalidUvQuality {
        /// Requested offset in the protected maps.
        set: usize,
        /// Invalid field name.
        field: &'static str,
    },
    /// A source triangle fails a requested quality constraint before reduction.
    UvQuality {
        /// Offset in the protected maps.
        set: usize,
        /// Original triangle.
        face: usize,
        /// Failed measurement or limit.
        issue: UvQualityIssue,
    },
    /// Global check could not complete. Row numbers refer to reduced rows.
    Check(SurfaceDistanceError),
    /// A pair of surviving triangles intersects in their interiors.
    Intersection {
        /// Rows in the original triangle buffer.
        source_faces: [usize; 2],
        /// Type of interior intersection.
        relation: TriangleRelation,
    },
}

impl fmt::Display for SimplifyError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Index(e) => e.fmt(f),
            Self::NonFiniteVertex(v) => write!(f, "vertex {v} is nonfinite"),
            Self::Degenerate(i) => write!(f, "triangle {i} is degenerate or too thin"),
            Self::UnreferencedLock(v) => write!(f, "locked vertex {v} has no incident triangle"),
            Self::RegionCount { expected, actual } => {
                write!(f, "expected {expected} triangle regions, got {actual}")
            }
            Self::InvalidDisplacement => f.write_str("maximum displacement must be nonnegative"),
            Self::Edge { endpoints, kind } => {
                write!(f, "edge {endpoints:?} has invalid incidence {kind:?}")
            }
            Self::Duplicate(pair) => write!(f, "duplicate triangles {pair:?}"),
            Self::DisconnectedFans(v) => write!(f, "vertex {v} has disconnected fans"),
            Self::UvCount {
                set,
                expected,
                actual,
            } => write!(f, "UV set {set} expected {expected} rows, got {actual}"),
            Self::UvIndex { set, source, index } => write!(
                f,
                "UV set {set} face {} corner {} references missing row {index}",
                source.face, source.corner
            ),
            Self::NonFiniteUv { set, source } => write!(
                f,
                "UV set {set} face {} corner {} is nonfinite",
                source.face, source.corner
            ),
            Self::DegenerateUv { set, face } => {
                write!(f, "UV set {set} triangle {face} is degenerate")
            }
            Self::InvalidUvQuality { set, field } => {
                write!(f, "UV set {set} has invalid quality parameter {field}")
            }
            Self::UvQuality { set, face, issue } => write!(
                f,
                "UV set {set} triangle {face} failed quality check: {issue:?}"
            ),
            Self::Check(e) => e.fmt(f),
            Self::Intersection {
                source_faces,
                relation,
            } => write!(
                f,
                "{relation:?} between triangles from source faces {source_faces:?}"
            ),
        }
    }
}
impl core::error::Error for SimplifyError {}

/// Reduce an oriented triangle manifold directly in index space.
///
/// All output vertices retain their original positions. Boundary, region interface and
/// caller-locked vertices are excluded from both sides of every collapse.
/// Directional candidates are ordered by accumulated squared plane error,
/// edge length and source indices. Each batch contracts independent edges.
/// The link condition guards local topology. Surviving normals must keep a
/// positive dot product with both their previous and original directions.
/// The two newly joined edge pairs must not fold flat onto each other.
/// Storage scales with position and triangle counts. Sorting candidates
/// takes O(t log t) per pass for t active triangles. High-valence stars and
/// many small batches can make the total work quadratic or worse.
///
/// Compare `result.triangles.len()` to the target. Constraints can stop the
/// search above it. An interior edge removes two triangles so an odd
/// reduction request can remove one extra triangle. Input buffers remain
/// unchanged. Unreferenced positions are ignored.
///
/// Local checks cannot rule out self-intersections. Set
/// [`SimplifyOptions::max_intersection_pairs`] to reject interior crossings
/// and overlaps, including any already present. Even that check permits
/// contacts along triangle boundaries and cannot certify a solid.
///
/// # Errors
///
/// Requires valid indices, consistently wound single-fan vertices, at most
/// two incident triangles per edge and distinct triangles. The smallest
/// altitude of each triangle must exceed 1e-10 times its longest edge.
/// Protected maps require a complete stream, finite referenced coordinates
/// and nonzero UV area on every source triangle. Invalid options or an
/// unsuccessful requested global check also fail.
///
/// ```
/// use exedra_mesh_ops::simplify::{SimplifyOptions, simplify_indexed};
/// let positions = [[0.,0.,0.], [1.,0.,0.], [0.,1.,0.]];
/// let faces = [[0_i32,1,2]];
/// let reduced = simplify_indexed(&positions, &faces, &SimplifyOptions::new(0))?;
/// assert_eq!(reduced.triangles, [[0,1,2]]); // all three vertices are on the boundary
/// assert_eq!(reduced.source_corners, [[0,1,2]]);
/// # Ok::<(), exedra_mesh_ops::simplify::SimplifyError>(())
/// ```
pub fn simplify_indexed<I: Copy + Into<i64>>(
    positions: &[[f32; 3]],
    triangles: &[[I; 3]],
    options: &SimplifyOptions<'_>,
) -> Result<SimplifiedTriangles, SimplifyError> {
    use SimplifyError as Error;
    if options.max_displacement.is_nan() || options.max_displacement < 0.0 {
        return Err(Error::InvalidDisplacement);
    }
    if let Some(regions) = options.triangle_regions
        && regions.len() != triangles.len()
    {
        return Err(Error::RegionCount {
            expected: triangles.len(),
            actual: regions.len(),
        });
    }
    let edges = inspect_indexed_edges(triangles, PartitionIndices::Original(positions.len()))
        .map_err(Error::Index)?;
    let mut locked = vec![false; positions.len()];
    let mut used = vec![false; positions.len()];
    let mut rows = Vec::with_capacity(triangles.len());
    for (face, t) in triangles.iter().enumerate() {
        let ids = t.map(|v| u32::try_from(v.into()).expect("validated index"));
        for id in ids {
            if !positions[id as usize].iter().all(|x| x.is_finite()) {
                return Err(Error::NonFiniteVertex(id));
            }
            used[id as usize] = true;
        }
        let n = normal(positions, ids).ok_or(Error::Degenerate(face))?;
        rows.push(Row {
            ids,
            face,
            corners: [3 * face, 3 * face + 1, 3 * face + 2],
            original: n,
        });
    }
    for &id in options.locked_vertices {
        if !used.get(id as usize).copied().unwrap_or(false) {
            return Err(Error::UnreferencedLock(id));
        }
        locked[id as usize] = true;
    }
    drop(used);
    for (set, uv) in options.protected_uvs.iter().enumerate() {
        uv.validate(set, positions.len(), &rows)?;
    }
    for constraint in options.uv_quality {
        constraint.validate(options.protected_uvs, positions, &rows)?;
    }
    for edge in edges.edges() {
        match edge.kind {
            IndexedEdgeKind::Opposite => {
                let (a, b) = (edge.uses[0].source, edge.uses[1].source);
                if rows[a.face].ids[(a.corner + 2) % 3] == rows[b.face].ids[(b.corner + 2) % 3] {
                    return Err(Error::Duplicate([a.face, b.face]));
                }
                if !options
                    .triangle_regions
                    .is_some_and(|r| r[a.face] != r[b.face])
                    && !options.protected_uvs.iter().any(|uv| uv.seam(&rows, a, b))
                {
                    continue;
                }
            }
            IndexedEdgeKind::Boundary => {}
            kind => {
                return Err(Error::Edge {
                    endpoints: edge.endpoints,
                    kind,
                });
            }
        }
        for v in edge.endpoints {
            locked[v as usize] = true;
        }
    }
    for vertex in edges.vertex_fans().vertices() {
        if vertex.fans().len() > 1 {
            return Err(Error::DisconnectedFans(vertex.label));
        }
    }
    drop(edges);
    let mut stats = SimplifyStats {
        locked_vertices: locked.iter().filter(|&&v| v).count(),
        ..SimplifyStats::default()
    };
    if rows.len() > options.target_triangles {
        reduce(positions, &mut rows, &locked, options, &mut stats);
    }
    let mut result = SimplifiedTriangles {
        triangles: Vec::with_capacity(rows.len()),
        source_faces: Vec::with_capacity(rows.len()),
        source_corners: Vec::with_capacity(rows.len()),
        stats,
    };
    for row in rows {
        result.triangles.push(row.ids);
        result.source_faces.push(row.face);
        result.source_corners.push(row.corners);
    }
    if let Some(limit) = options.max_intersection_pairs
        && !result.triangles.is_empty()
    {
        let world = result
            .triangles
            .iter()
            .map(|t| t.map(|i| promote(positions[i as usize])))
            .collect();
        let found = SurfaceIndex::from_owned(world)
            .and_then(|index| index.interior_intersections(limit, 1))
            .map_err(Error::Check)?;
        if let Some(pair) = found.examples.first() {
            return Err(Error::Intersection {
                source_faces: [
                    result.source_faces[pair.first],
                    result.source_faces[pair.second],
                ],
                relation: pair.relation,
            });
        }
    }
    Ok(result)
}

type Point = [f64; 3];

struct Row {
    ids: [u32; 3],
    face: usize,
    corners: [usize; 3],
    original: Point,
}

fn normal(positions: &[[f32; 3]], ids: [u32; 3]) -> Option<Point> {
    let [a, b, c] = ids.map(|id| promote(positions[id as usize]));
    let ab = sub(b, a);
    let ac = sub(c, a);
    let bc = sub(c, b);
    let n = cross(ab, ac);
    let longest = dot(ab, ab).max(dot(ac, ac)).max(dot(bc, bc));
    (norm(n) > 1e-10 * longest).then_some(n)
}

#[cfg(test)]
mod tests;
