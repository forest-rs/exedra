// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Operand validation: the input contract of the Boolean pipeline.
//!
//! Every later stage assumes each operand is a closed, edge- and
//! vertex-manifold surface with finite coordinates, positive enclosed volume,
//! nondegenerate faces, a face enumeration that tiles every face, and a surface
//! that never passes through itself. An operand violating that contract used
//! to surface much later as a deferred split or an internal invariant
//! violation, which misattributed the fault. Checking it up front makes those
//! later diagnostics mean what they say.
//!
//! The checks cost what the operation costs. Facts every ray cast depends on
//! are global but cheap: one scan for non-finite positions and boundary
//! half-edges, and the signed volume, zero-area faces and fan folds tallied
//! while the broad phase enumerates triangles anyway. Self-intersection and
//! pinched vertices are checked where the operation works: the faces the other
//! operand meets, against the operand's whole broad-phase hierarchy.
//! Elsewhere the operand is trusted and passes into the result unchanged; a
//! crossing there is neither found nor reported. Checking the whole surface
//! would roughly double the cost of a Boolean on a large operand. Every result
//! is certified on the faces the operation created, so chains of Booleans
//! starting from valid solids stay valid, but a surface that already crosses
//! itself away from the cut, such as a result kept under
//! [`super::RoundingCrossingPolicy::Accept`], carries that crossing on.
//!
//! Exact `orient3d`/`orient2d` signs decide whether a triangle pair's
//! interiors meet. Only crossing and same-facing coplanar overlap are
//! refused: a solid may touch itself at a point, along an edge, or face to
//! face, as regularized Boolean results do. A pair cannot always tell those
//! apart alone: a surface subdivided exactly where it passes through another
//! meets it only along its own edges, each triangle touching from one side.
//! Where an edge lies on another triangle, the triangles across both edges
//! decide whether the surface continues through or turns back.

use alloc::vec::Vec;

use exedra_math::predicates::{Orientation, Orientation3d, orient2d, orient3d};
use exedra_math::{cross, narrow, promote, sub};
use exedra_mesh::{FaceId, Mesh, VertexId};

use super::diag::{BooleanDiagnostic, BooleanDiagnostics, BooleanFailureKind};
use super::slot_table::SlotTable;
use super::{Aabb, BooleanBvh, BooleanScratch, BooleanTriangleRef, FaceDefect, TriangleEntry};

/// Why an operand cannot enter the Boolean pipeline.
///
/// Face, vertex and triangle identities refer to the operand named by
/// [`super::BooleanError::InvalidOperand`].
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
#[non_exhaustive]
pub enum BooleanOperandIssue {
    /// A vertex position is NaN or infinite.
    NonFinitePosition {
        /// The offending vertex.
        vertex: VertexId,
    },
    /// The surface is open: some half-edges border no face.
    OpenBoundary {
        /// Number of boundary half-edges.
        boundary_edges: u64,
    },
    /// The faces around a vertex form more than one fan, so the surface is
    /// pinched there.
    NonManifoldVertex {
        /// The pinched vertex.
        vertex: VertexId,
    },
    /// Every triangle of a face has zero area.
    DegenerateFace {
        /// The zero-area face.
        face: FaceId,
    },
    /// [`exedra_mesh::FaceTriangulation::Fan`] does not tile this face: some fan triangle
    /// from its first corner is degenerate or winds against the others, as
    /// happens at reflex or collinear corners. [`exedra_mesh::FaceTriangulation::Robust`]
    /// triangulates such faces.
    FanUnsafeFace {
        /// The face the fan cannot tile.
        face: FaceId,
    },
    /// The closed surface encloses zero or negative signed volume: it is
    /// inside out or flat.
    NonPositiveVolume,
    /// The surface passes through itself at two triangles of the operand:
    /// they cross, overlap in one plane facing the same way, or one's edge
    /// lies on the other while the surface continues through it there.
    /// Contact without crossing is accepted.
    SelfIntersection {
        /// One of the meeting triangles.
        first: BooleanTriangleRef,
        /// The other meeting triangle.
        second: BooleanTriangleRef,
    },
}

impl core::fmt::Display for BooleanOperandIssue {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::NonFinitePosition { vertex } => {
                write!(f, "vertex {} has a non-finite position", vertex.index())
            }
            Self::OpenBoundary { boundary_edges } => {
                write!(f, "surface is open ({boundary_edges} boundary half-edges)")
            }
            Self::NonManifoldVertex { vertex } => {
                write!(f, "surface is pinched at vertex {}", vertex.index())
            }
            Self::DegenerateFace { face } => write!(f, "face {} has zero area", face.index()),
            Self::FanUnsafeFace { face } => write!(
                f,
                "a fan does not triangulate face {}; use robust triangulation",
                face.index()
            ),
            Self::NonPositiveVolume => f.write_str("surface encloses no positive volume"),
            Self::SelfIntersection { first, second } => write!(
                f,
                "face {} tri {} crosses face {} tri {}",
                first.face.index(),
                first.triangle_index,
                second.face.index(),
                second.triangle_index
            ),
        }
    }
}

/// Checks one operand against the pipeline's input contract.
///
/// `bvh` must be `mesh`'s broad-phase hierarchy and `reached` the faces the
/// other operand meets. The first violation found is recorded in
/// `diagnostics` and returned; checks run from cheapest to most expensive, so
/// a topologically broken operand never pays for the geometric scan.
pub(super) fn validate_operand(
    mesh: &Mesh,
    bvh: &BooleanBvh,
    reached: &SlotTable<()>,
    scratch: &mut BooleanScratch,
    diagnostics: &mut BooleanDiagnostics,
) -> Result<(), BooleanOperandIssue> {
    let result = check_topology(mesh, reached)
        .and_then(|_steps| check_faces(bvh))
        .and_then(|()| check_volume(bvh))
        .and_then(|()| check_self_intersection(mesh, bvh, reached, scratch));
    if let Err(issue) = result {
        let (kind, detail) = match issue {
            BooleanOperandIssue::NonFinitePosition { .. } => (
                BooleanFailureKind::NumericalInstability,
                "operand vertex position is not finite",
            ),
            BooleanOperandIssue::OpenBoundary { .. } => (
                BooleanFailureKind::NonManifoldInput,
                "operand surface is open",
            ),
            BooleanOperandIssue::NonManifoldVertex { .. } => (
                BooleanFailureKind::NonManifoldInput,
                "operand surface is pinched at a vertex",
            ),
            BooleanOperandIssue::DegenerateFace { .. } => (
                BooleanFailureKind::DegenerateTriangle,
                "operand face has zero area",
            ),
            BooleanOperandIssue::FanUnsafeFace { .. } => (
                BooleanFailureKind::UnsupportedTriangulation,
                "fan triangulation does not tile an operand face",
            ),
            BooleanOperandIssue::NonPositiveVolume => (
                BooleanFailureKind::InvertedInput,
                "operand encloses no positive volume",
            ),
            BooleanOperandIssue::SelfIntersection { .. } => (
                BooleanFailureKind::SelfIntersectionDetected,
                "operand surface crosses itself",
            ),
        };
        diagnostics.push(BooleanDiagnostic {
            kind,
            a: None,
            b: None,
            detail,
        });
    }
    result
}

/// Finite coordinates and no boundary half-edges anywhere, and one fan of
/// faces around every corner of a reached face.
///
/// Classification casts rays through the whole operand, so the first two are
/// checked everywhere; both are single scans of dense storage. A pinched
/// vertex only matters where the operation edits, so only reached corners are
/// walked.
///
/// Returns the rotation steps walked: each fan around a reached corner is
/// walked once, however many reached faces share it.
fn check_topology(mesh: &Mesh, reached: &SlotTable<()>) -> Result<usize, BooleanOperandIssue> {
    for vertex in mesh.vertices() {
        let position = mesh
            .vertex_position(vertex)
            .expect("live mesh vertex must have a required position");
        if !position.iter().all(|coordinate| coordinate.is_finite()) {
            return Err(BooleanOperandIssue::NonFinitePosition { vertex });
        }
    }
    let boundary_edges = mesh
        .half_edges()
        .filter(|&half_edge| mesh.face(half_edge) == Some(FaceId::OUTSIDE))
        .count() as u64;
    if boundary_edges > 0 {
        return Err(BooleanOperandIssue::OpenBoundary { boundary_edges });
    }
    // Outgoing half-edges met by earlier walks. Any walk that fails returns,
    // so a corner already met lies on a fan that passed and needs no second
    // walk; the walks cost each fan's size once.
    let mut walked = SlotTable::default();
    let mut steps = 0_usize;
    for face in mesh.faces().filter(|face| reached.contains(face.index())) {
        for half_edge in mesh.face_loop(face) {
            let Some(vertex) = mesh.from_vertex(half_edge) else {
                continue;
            };
            if walked.contains(half_edge.index()) {
                continue;
            }
            // Rotating from this corner must return to it through every face
            // around the vertex, and the stored outgoing edge must be on that
            // same fan. A second fan at the vertex is caught from its own
            // corners, which no walk has met.
            let mut fan_steps = 0_usize;
            let mut cursor = half_edge;
            let mut saw_stored = mesh.vertex_out(vertex) == Some(half_edge);
            walked.insert(half_edge.index(), ());
            loop {
                fan_steps += 1;
                let Some(next) = mesh.twin(cursor).and_then(|twin| mesh.next(twin)) else {
                    return Err(BooleanOperandIssue::NonManifoldVertex { vertex });
                };
                if next == half_edge {
                    break;
                }
                saw_stored |= mesh.vertex_out(vertex) == Some(next);
                if fan_steps > mesh.half_edge_count() {
                    return Err(BooleanOperandIssue::NonManifoldVertex { vertex });
                }
                walked.insert(next.index(), ());
                cursor = next;
            }
            if !saw_stored {
                return Err(BooleanOperandIssue::NonManifoldVertex { vertex });
            }
            steps += fan_steps;
        }
    }
    Ok(steps)
}

/// Every face has area, and under [`exedra_mesh::FaceTriangulation::Fan`] its fan is a
/// proper triangulation; both were tallied while enumerating triangles.
fn check_faces(bvh: &BooleanBvh) -> Result<(), BooleanOperandIssue> {
    if let Some(face) = bvh.tally.degenerate_face {
        return Err(BooleanOperandIssue::DegenerateFace { face });
    }
    if let Some(face) = bvh.tally.fan_unsafe_face {
        return Err(BooleanOperandIssue::FanUnsafeFace { face });
    }
    Ok(())
}

/// Positive signed volume over the enumerated triangles.
///
/// The sum is an ordinary f64 evaluation, not an exact predicate. A closed
/// surface whose volume rounds to zero is refused with every inside-out one;
/// a solid that thin has no reliable inside for classification either.
fn check_volume(bvh: &BooleanBvh) -> Result<(), BooleanOperandIssue> {
    if bvh.is_empty() || bvh.tally.volume6 > 0.0 {
        Ok(())
    } else {
        Err(BooleanOperandIssue::NonPositiveVolume)
    }
}

fn check_self_intersection(
    mesh: &Mesh,
    bvh: &BooleanBvh,
    reached: &SlotTable<()>,
    scratch: &mut BooleanScratch,
) -> Result<(), BooleanOperandIssue> {
    let surface = Surface {
        mesh,
        parts: [Some(SurfacePart::same(bvh)), None, None],
    };
    let entries = bvh.entries();
    let marked: Vec<bool> = entries
        .iter()
        .map(|entry| reached.contains(entry.reference.face.index()))
        .collect();
    // `check_faces` already refused zero-area entries.
    let plane = |entry: &TriangleEntry| {
        Plane::new(triangle_points(entry).expect("validated faces have area"))
    };
    let mut found = None;
    bvh.for_each_self_overlap_marked(&marked, &mut scratch.node_pair_stack, |first, second| {
        let (left, right) = (&entries[first], &entries[second]);
        // One face's enumeration is a proper tiling of its projection unless
        // the robust triangulator fell back to a fan; `check_faces` already
        // proved the fan case. A tiling cannot overlap itself in 3D.
        if left.reference.face == right.reference.face && left.tiles_face {
            return false;
        }
        // Neighbours across a consistently oriented edge cannot cross; most
        // candidate pairs are such neighbours, settled before any geometry.
        if shares_oriented_edge(left.vertices, right.vertices) {
            return false;
        }
        if !surface.crosses(&plane(left), &plane(right), (0, first), (0, second)) {
            return false;
        }
        let (first, second) = if left.reference <= right.reference {
            (left.reference, right.reference)
        } else {
            (right.reference, left.reference)
        };
        found = Some(BooleanOperandIssue::SelfIntersection { first, second });
        true
    });
    found.map_or(Ok(()), Err)
}

/// Operand faces carried into a Boolean result without modification.
pub(super) struct UnchangedFaces<'a> {
    /// That operand's broad-phase hierarchy, built before splitting.
    pub(super) bvh: &'a BooleanBvh,
    /// Face slots emitted with their original corners, each with the result
    /// face it became.
    pub(super) faces: &'a SlotTable<FaceId>,
    /// Whether the result reverses them (B's faces in a difference).
    pub(super) flipped: bool,
}

/// Most crossing witnesses a check records; the count covers every crossing.
pub(super) const MAX_CROSSING_WITNESSES: usize = 16;

/// Triangle pairs of a Boolean result that cross each other.
#[derive(Default)]
pub(super) struct Crossings {
    /// Crossing pairs found; with `stop_at_first`, at most one.
    pub(super) count: u64,
    /// The first [`MAX_CROSSING_WITNESSES`] pairs, in traversal order.
    pub(super) witnesses: Vec<Crossing>,
}

/// One crossing pair: a triangle of a created face and the triangle it
/// crosses, with both at stored precision.
pub(super) struct Crossing {
    /// The created result face.
    pub(super) face: FaceId,
    /// The face it crosses.
    pub(super) other: CrossedFace,
    /// The created face's triangle, then the other triangle, as oriented in
    /// the result.
    pub(super) triangles: [[[f32; 3]; 3]; 2],
}

/// The face a created face's triangle crosses.
pub(super) enum CrossedFace {
    /// Another created result face.
    Created(FaceId),
    /// An unchanged face of operand `0` (A) or `1` (B), by its operand id.
    Unchanged(usize, FaceId),
}

impl Crossings {
    fn record(&mut self, crossing: impl FnOnce() -> Crossing) {
        self.count += 1;
        if self.witnesses.len() < MAX_CROSSING_WITNESSES {
            self.witnesses.push(crossing());
        }
    }
}

/// Checks the faces of a Boolean result that the operation created or
/// re-cornered (`fresh`): each must triangulate robustly without degenerate
/// triangles, or the first that does not is returned. Triangles of fresh faces
/// that cross the rest of the result are then collected, stopping at the first
/// when `stop_at_first` is set.
///
/// Only fresh faces are triangulated. Pairs of unchanged operand faces are
/// not re-tested: each operand was validated, and two operand faces that
/// cross each other produce a cut, so neither would be unchanged. Unchanged
/// faces are taken from the operands' broad-phase hierarchies instead of being
/// enumerated again.
pub(super) fn check_result<'a>(
    mesh: &'a Mesh,
    fresh: &[FaceId],
    unchanged: [UnchangedFaces<'a>; 2],
    stop_at_first: bool,
    scratch: &mut BooleanScratch,
) -> Result<Crossings, (FaceId, FaceDefect)> {
    let bvh = BooleanBvh::build_checked_faces(mesh, fresh.iter().copied(), scratch)?;
    let points: Vec<Plane> = bvh
        .entries()
        .iter()
        .map(|entry| Plane::new(triangle_points(entry).expect("checked faces have area")))
        .collect();
    let entries = bvh.entries();
    let part = |operand: &UnchangedFaces<'a>| SurfacePart {
        bvh: operand.bvh,
        faces: Some(operand.faces),
        flipped: operand.flipped,
    };
    let surface = Surface {
        mesh,
        parts: [
            Some(SurfacePart::same(&bvh)),
            Some(part(&unchanged[0])),
            Some(part(&unchanged[1])),
        ],
    };
    let mut crossings = Crossings::default();
    bvh.for_each_self_overlap(&mut scratch.node_pair_stack, |first, second| {
        let (left, right) = (&entries[first], &entries[second]);
        if left.reference.face == right.reference.face && left.tiles_face
            || shares_oriented_edge(left.vertices, right.vertices)
            || !surface.crosses(&points[first], &points[second], (0, first), (0, second))
        {
            return false;
        }
        crossings.record(|| Crossing {
            face: left.reference.face,
            other: CrossedFace::Created(right.reference.face),
            triangles: [left.points, right.points],
        });
        stop_at_first
    });
    for (side, operand) in unchanged.iter().enumerate() {
        if stop_at_first && crossings.count > 0 {
            break;
        }
        let others = operand.bvh.entries();
        let kept: Vec<bool> = others
            .iter()
            .map(|other| operand.faces.contains(other.reference.face.index()))
            .collect();
        bvh.for_each_overlap(
            operand.bvh,
            &kept,
            &mut scratch.node_pair_stack,
            |fresh_index, index| {
                let other = &others[index];
                let Some(mut other_points) = triangle_points(other) else {
                    return false;
                };
                if operand.flipped {
                    other_points.swap(1, 2);
                }
                if !surface.crosses(
                    &points[fresh_index],
                    &Plane::new(other_points),
                    (0, fresh_index),
                    (side + 1, index),
                ) {
                    return false;
                }
                let mut other_corners = other.points;
                if operand.flipped {
                    other_corners.swap(1, 2);
                }
                crossings.record(|| Crossing {
                    face: entries[fresh_index].reference.face,
                    other: CrossedFace::Unchanged(side, other.reference.face),
                    triangles: [entries[fresh_index].points, other_corners],
                });
                stop_at_first
            },
        );
    }
    Ok(crossings)
}

/// Whether the triangles traverse one edge in opposite directions.
fn shares_oriented_edge<T: PartialEq + Copy>(left: [T; 3], right: [T; 3]) -> bool {
    (0..3).any(|i| {
        let (p, q) = (left[i], left[(i + 1) % 3]);
        (0..3).any(|j| right[j] == q && right[(j + 1) % 3] == p)
    })
}

/// Promoted corner positions, or `None` for an exactly zero-area triangle.
fn triangle_points(entry: &TriangleEntry) -> Option<[[f64; 3]; 3]> {
    let points = entry.points.map(promote);
    (cross(sub(points[1], points[0]), sub(points[2], points[0])) != [0.0; 3]).then_some(points)
}

/// How two nondegenerate triangles meet, as far as the pair alone decides.
enum Meeting {
    /// Their interiors are disjoint.
    Apart,
    /// The surfaces pass through each other, or lie in one plane overlapping
    /// with the same facing.
    Cross,
    /// An edge of one lies in the other's plane and overlaps the other along
    /// a segment. Neither crosses the other, but the surface may still pass
    /// through there: that depends on the triangles across the edges.
    Edge(EdgeContact),
}

/// An edge of one triangle lying on the other along a segment.
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
struct EdgeContact {
    /// The triangle whose edge it is: `0` for the first of the pair, `1` for
    /// the second.
    owner: usize,
    /// That edge, from corner `edge` to the next.
    edge: usize,
    /// The other triangle's edge the segment runs along, or `None` when it
    /// runs through the other's interior.
    along: Option<usize>,
}

/// How the interiors of two nondegenerate triangles meet.
///
/// Contact is not crossing. Triangles that meet only at points of their
/// boundaries (a corner on a face, an edge along a face, two edges crossing)
/// and coplanar triangles facing opposite ways (two shells pressed together)
/// touch without sharing interior points. Crossing needs each triangle to
/// have corners strictly on both sides of the other's plane; each then meets
/// the planes' common line in a segment whose interior lies inside the
/// triangle, and the triangles cross exactly when those segments overlap in
/// more than a point.
///
/// An edge lying on the other triangle along a segment is reported as
/// [`Meeting::Edge`]: the surface continues across that edge, and a surface
/// subdivided along the line where it passes through another meets it only in
/// such contacts. [`Surface::crosses`] settles them.
fn meet(left_plane: &Plane, right_plane: &Plane) -> Meeting {
    let (left, right) = (left_plane.corners, right_plane.corners);
    // Neighbours across a consistently oriented edge cannot cross: bent, they
    // meet only along it; folded flat, they face opposite ways. This is most
    // candidate pairs, decided without a predicate.
    if shares_oriented_edge(left, right) {
        return Meeting::Apart;
    }
    let right_sides = right.map(|point| side_sign(left_plane.side(point)));
    if right_sides == [0; 3] {
        return if coplanar_overlap(left_plane, right_plane) {
            Meeting::Cross
        } else {
            Meeting::Apart
        };
    }
    if let Some(edge) = edge_on_plane(right_sides) {
        return edge_contact(left_plane, right, edge, 1);
    }
    let Some((right_apex, right_rest)) = lone_corner(right_sides) else {
        return Meeting::Apart;
    };
    // Right straddles left's plane, so a left edge lying in right's plane
    // can overlap right; that is the only other edge contact.
    let left_sides = left.map(|point| side_sign(right_plane.side(point)));
    if let Some(edge) = edge_on_plane(left_sides) {
        return edge_contact(right_plane, left, edge, 0);
    }
    let Some((left_apex, left_rest)) = lone_corner(left_sides) else {
        return Meeting::Apart;
    };
    // Each segment end is where an edge from the lone corner meets the other
    // plane. Along d = n_left x n_right, the end on right's edge (apex, r)
    // lies beyond the end on left's edge (apex, l) exactly when
    // side(left apex) * side(right apex) * orient3d(left apex, l, right apex, r)
    // is positive.
    let factor = left_sides[left_apex] * right_sides[right_apex];
    let (mut right_ahead, mut right_behind) = (false, false);
    for l in left_rest {
        for r in right_rest {
            let order = factor
                * side_sign(tetrahedron_side(
                    left[left_apex],
                    left[l],
                    right[right_apex],
                    right[r],
                ));
            right_ahead |= order > 0;
            right_behind |= order < 0;
        }
    }
    if right_ahead && right_behind {
        Meeting::Cross
    } else {
        Meeting::Apart
    }
}

/// The edge, by its first corner, whose ends are both on the plane while the
/// third corner is off it.
fn edge_on_plane(sides: [i8; 3]) -> Option<usize> {
    match sides {
        [0, 0, s] if s != 0 => Some(0),
        [s, 0, 0] if s != 0 => Some(1),
        [0, s, 0] if s != 0 => Some(2),
        _ => None,
    }
}

/// [`Meeting::Edge`] when edge `edge` of `owner_corners`, lying in `face`'s
/// plane, overlaps `face` along a segment; otherwise [`Meeting::Apart`].
fn edge_contact(face: &Plane, owner_corners: [[f64; 3]; 3], edge: usize, owner: usize) -> Meeting {
    let (from, to) = (owner_corners[edge], owner_corners[(edge + 1) % 3]);
    match segment_contact(face, from, to) {
        Some(along) => Meeting::Edge(EdgeContact { owner, edge, along }),
        None => Meeting::Apart,
    }
}

/// Where segment `from`-`to`, lying in `face`'s plane, overlaps the
/// triangle in more than a point: `Some(None)` through its interior,
/// `Some(Some(k))` along its edge `k`, or `None`.
///
/// Exact 2D signs in a projection that keeps the triangle nondegenerate
/// decide, since all five points lie exactly in one plane. A segment meets
/// the open triangle unless the line of a triangle edge or the segment's own
/// line separates them.
fn segment_contact(face: &Plane, from: [f64; 3], to: [f64; 3]) -> Option<Option<usize>> {
    let ((u, v), winding) = face.projection();
    let flat = |point: [f64; 3]| [point[u], point[v]];
    let corners = face.corners.map(flat);
    let (from, to) = (flat(from), flat(to));
    for k in 0..3 {
        let (a, b) = (corners[k], corners[(k + 1) % 3]);
        let (from_side, to_side) = (orient2d(a, b, from), orient2d(a, b, to));
        if from_side == Orientation::Collinear && to_side == Orientation::Collinear {
            return spans_overlap([a, b], [from, to]).then_some(Some(k));
        }
        if from_side != winding && to_side != winding {
            return None;
        }
    }
    let sides = corners.map(|corner| orient2d(from, to, corner));
    (sides.contains(&Orientation::Ccw) && sides.contains(&Orientation::Cw)).then_some(None)
}

/// Whether two collinear segments share more than a point.
fn spans_overlap(first: [[f64; 2]; 2], second: [[f64; 2]; 2]) -> bool {
    // A nondegenerate triangle edge varies in at least one coordinate.
    let axis = usize::from(first[0][0] == first[1][0]);
    let span = |segment: [[f64; 2]; 2]| {
        let (a, b) = (segment[0][axis], segment[1][axis]);
        (a.min(b), a.max(b))
    };
    let ((first_low, first_high), (second_low, second_high)) = (span(first), span(second));
    first_low.max(second_low) < first_high.min(second_high)
}

/// The triangles of one surface, for following it across a triangle's edge.
///
/// A surface may be assembled from several broad-phase hierarchies, such as a
/// Boolean result's created faces plus each operand's unchanged ones. A
/// triangle is named by its part and its entry index there.
struct Surface<'a> {
    /// The mesh whose faces the parts' triangles tile.
    mesh: &'a Mesh,
    parts: [Option<SurfacePart<'a>>; 3],
}

struct SurfacePart<'a> {
    bvh: &'a BooleanBvh,
    /// The face of [`Surface::mesh`] each entry's face became, or `None`
    /// when the hierarchy was built over that mesh itself.
    faces: Option<&'a SlotTable<FaceId>>,
    /// Whether the surface reverses these triangles.
    flipped: bool,
}

impl<'a> SurfacePart<'a> {
    fn same(bvh: &'a BooleanBvh) -> Self {
        Self {
            bvh,
            faces: None,
            flipped: false,
        }
    }

    fn face(&self, entry: usize) -> Option<FaceId> {
        let face = self.bvh.entries()[entry].reference.face;
        match self.faces {
            Some(faces) => faces.get(face.index()),
            None => Some(face),
        }
    }

    /// The entry's corners, wound as in the surface.
    fn corners(&self, entry: usize) -> [[f64; 3]; 3] {
        let mut corners = self.bvh.entries()[entry].points.map(promote);
        if self.flipped {
            corners.swap(1, 2);
        }
        corners
    }
}

impl Surface<'_> {
    fn part(&self, part: usize) -> &SurfacePart<'_> {
        self.parts[part]
            .as_ref()
            .expect("triangles name parts of the surface")
    }

    /// Whether two triangles of the surface cross, deciding edge contacts by
    /// the triangles around them; see [`sheets_cross`].
    fn crosses(
        &self,
        left_plane: &Plane,
        right_plane: &Plane,
        left: (usize, usize),
        right: (usize, usize),
    ) -> bool {
        match meet(left_plane, right_plane) {
            Meeting::Apart => false,
            Meeting::Cross => true,
            Meeting::Edge(contact) => {
                self.edge_contact_crosses([(left_plane, left), (right_plane, right)], contact)
            }
        }
    }

    fn edge_contact_crosses(
        &self,
        pair: [(&Plane, (usize, usize)); 2],
        contact: EdgeContact,
    ) -> bool {
        let (owner_plane, owner) = pair[contact.owner];
        let (face_plane, face) = pair[1 - contact.owner];
        let (from, to) = (
            owner_plane.corners[contact.edge],
            owner_plane.corners[(contact.edge + 1) % 3],
        );
        // A neighbour that cannot be found means the tiling is not what
        // validation assumed; refuse rather than certify.
        let Some(owner_across) = self.across(owner, from, to) else {
            return true;
        };
        let face_across = match contact.along {
            None => None,
            Some(k) => {
                let (a, b) = (face_plane.corners[k], face_plane.corners[(k + 1) % 3]);
                let Some(corners) = self.across(face, a, b) else {
                    return true;
                };
                let Some(apex) = apex(corners, a, b) else {
                    return true;
                };
                Some((Plane::new(corners), apex))
            }
        };
        let Some(across_apex) = apex(owner_across, to, from) else {
            return true;
        };
        sheets_cross(
            face_plane,
            face_across.as_ref().map(|(plane, apex)| (plane, *apex)),
            [
                (
                    owner_plane.corners,
                    owner_plane.corners[(contact.edge + 2) % 3],
                ),
                (owner_across, across_apex),
            ],
        )
    }

    /// The triangle across edge `from`-`to` of the named triangle, wound as in
    /// the surface: in the same face across a triangulation diagonal, else in
    /// the face across that mesh edge.
    fn across(
        &self,
        (part, entry): (usize, usize),
        from: [f64; 3],
        to: [f64; 3],
    ) -> Option<[[f64; 3]; 3]> {
        let mesh = self.mesh;
        let face = self.part(part).face(entry)?;
        let position = |vertex: Option<VertexId>| {
            vertex
                .and_then(|vertex| mesh.vertex_position(vertex))
                .map(|position| promote(*position))
        };
        let beyond = match mesh.face_loop(face).find(|&half_edge| {
            position(mesh.from_vertex(half_edge)) == Some(from)
                && position(mesh.to_vertex(half_edge)) == Some(to)
        }) {
            Some(half_edge) => mesh.twin(half_edge).and_then(|twin| mesh.face(twin))?,
            None => face,
        };
        let mut bounds = Aabb::EMPTY;
        bounds.include_point(narrow(from));
        bounds.include_point(narrow(to));
        let mut found = None;
        for part in self.parts.iter().flatten() {
            part.bvh.for_each_within(bounds, |index| {
                if part.face(index) != Some(beyond) {
                    return false;
                }
                let corners = part.corners(index);
                let has_edge = (0..3).any(|k| corners[k] == to && corners[(k + 1) % 3] == from);
                if has_edge {
                    found = Some(corners);
                }
                has_edge
            });
            if found.is_some() {
                break;
            }
        }
        found
    }
}

/// The corner of `corners` that is neither `a` nor `b`, when there is one.
fn apex(corners: [[f64; 3]; 3], a: [f64; 3], b: [f64; 3]) -> Option<[f64; 3]> {
    let mut rest = corners
        .into_iter()
        .filter(|&corner| corner != a && corner != b);
    match (rest.next(), rest.next()) {
        (Some(corner), None) => Some(corner),
        _ => None,
    }
}

/// Whether two sheets of a closed oriented surface, meeting along a segment,
/// pass through each other there.
///
/// The first sheet is `face`, through whose interior the segment runs, or
/// `face` and the triangle `across` its edge along the segment, given with
/// that triangle's corner off the segment. The second sheet is the two
/// `wings` on either side of an edge lying on the first sheet, each with its
/// corner off the segment.
///
/// Around the segment's line the first sheet bounds a wedge of solid. The
/// sheets cross exactly when one wing leaves into that solid and the other
/// into the space outside it. A wing lying in a first-sheet plane beside that
/// sheet is pressed against it: facing the same way, the two overlap, which
/// counts as crossing; facing opposite ways, the solids behind them are on
/// opposite sides, so the wing counts as outside, as if each solid were
/// shrunk a little.
fn sheets_cross(
    face: &Plane,
    across: Option<(&Plane, [f64; 3])>,
    wings: [([[f64; 3]; 3], [f64; 3]); 2],
) -> bool {
    // Whether the edge between the first sheet's halves is convex (-1),
    // reflex (+1) or flat (0), read from where each half lies against the
    // other's plane; the two readings agree.
    let (other, bend) = match across {
        Some((plane, apex)) => (plane, side_sign(face.side(apex))),
        None => (face, 0),
    };
    let mut outside = [false; 2];
    for ((corners, apex), outside) in wings.into_iter().zip(&mut outside) {
        let (front, other_front) = (side_sign(face.side(apex)), side_sign(other.side(apex)));
        *outside = if (front == 0 && other_front == bend) || (other_front == 0 && front == bend) {
            let beside = if front == 0 { face } else { other };
            if same_facing(beside, &corners) {
                return true;
            }
            true
        } else {
            match bend {
                -1 => front > 0 || other_front > 0,
                1 => front > 0 && other_front > 0,
                _ => front > 0,
            }
        };
    }
    outside[0] != outside[1]
}

/// Whether a triangle lying in `plane`'s plane faces the same way.
fn same_facing(plane: &Plane, corners: &[[f64; 3]; 3]) -> bool {
    let ((u, v), winding) = plane.projection();
    let [a, b, c] = corners.map(|point| [point[u], point[v]]);
    orient2d(a, b, c) == winding
}

/// `orient3d`, answering repeated points without its exact path.
fn tetrahedron_side(a: [f64; 3], b: [f64; 3], c: [f64; 3], d: [f64; 3]) -> Orientation3d {
    if a == c || a == d || b == c || b == d {
        Orientation3d::Coplanar
    } else {
        orient3d(a, b, c, d)
    }
}

fn side_sign(side: Orientation3d) -> i8 {
    match side {
        Orientation3d::Above => 1,
        Orientation3d::Below => -1,
        Orientation3d::Coplanar => 0,
    }
}

/// The corner alone on its side of a plane, with the other two corners, when
/// the triangle has corners strictly on both sides.
fn lone_corner(sides: [i8; 3]) -> Option<(usize, [usize; 2])> {
    if !(sides.contains(&1) && sides.contains(&-1)) {
        return None;
    }
    (0..3)
        .find(|&corner| {
            let side = sides[corner];
            side != 0
                && (0..3)
                    .filter(|&other| other != corner)
                    .all(|other| sides[other] != side)
        })
        .map(|corner| (corner, [(corner + 1) % 3, (corner + 2) % 3]))
}

/// Whether two coplanar triangles facing the same way share interior area.
///
/// Convex polygons have disjoint interiors exactly when some edge line has
/// the other polygon entirely on or beyond it, so six exact edge tests decide.
/// A corner shared with the edge is on its line without a predicate, which
/// matters because coplanar neighbours share corners and those exact zeros
/// are the predicate's slowest case.
fn coplanar_overlap(left: &Plane, right: &Plane) -> bool {
    let ((u, v), winding) = left.projection();
    let project = |triangle: &[[f64; 3]; 3]| triangle.map(|p| [p[u], p[v]]);
    let (left_corners, right_corners) = (project(&left.corners), project(&right.corners));
    // Same plane, same projection: the cached winding answers directly.
    let right_winding = match (left.axis, right.axis) {
        (Some((axis, _)), Some((right_axis, right_winding))) if axis == right_axis => right_winding,
        _ => orient2d(right_corners[0], right_corners[1], right_corners[2]),
    };
    if right_winding != winding {
        return false;
    }
    let (left, right) = (left_corners, right_corners);
    // Neighbours sharing an edge overlap exactly when their apexes fold onto
    // one side of it.
    let mut shared = (0..3).filter(|&i| right.contains(&left[i]));
    if let (Some(first), Some(second), None) = (shared.next(), shared.next(), shared.next()) {
        let apex = |triangle: &[[f64; 2]; 3]| {
            *triangle
                .iter()
                .find(|&&p| p != left[first] && p != left[second])
                .expect("one corner off the shared edge")
        };
        return orient2d(left[first], left[second], apex(&left))
            == orient2d(left[first], left[second], apex(&right));
    }
    let separates = |edge_of: &[[f64; 2]; 3], other: &[[f64; 2]; 3]| {
        (0..3).any(|i| {
            let (a, b) = (edge_of[i], edge_of[(i + 1) % 3]);
            other
                .iter()
                .all(|&point| point == a || point == b || orient2d(a, b, point) != winding)
        })
    };
    !separates(&left, &right) && !separates(&right, &left)
}

/// A triangle's oriented plane, prepared for repeated exact side queries.
///
/// Solids are full of shared corners and axis-aligned faces, whose exact
/// zeros would otherwise send every query down `orient3d`'s exact-expansion
/// path. When the three corners share one coordinate, the sign factors into
/// the point's offset along that axis and the corners' 2D winding, computed
/// once. Otherwise the plane's normal is computed once and each query is
/// settled by a static error bound, deferring to `orient3d` only when the
/// point is too close to call.
struct Plane {
    corners: [[f64; 3]; 3],
    axis: Option<(usize, Orientation)>,
    /// `cross(b - a, c - a)` as rounded.
    normal: [f64; 3],
    /// Per axis, the absolute values of the two products forming that
    /// normal component, summed: the permanent of the error bound.
    magnitude: [f64; 3],
}

/// Relative error bound for `Plane::side`'s floating-point evaluation.
///
/// The evaluation has the shape of Shewchuk's `orient3d` (three coordinate
/// differences, 2x2 minors, one three-term dot product) with the triangle's
/// first corner as origin, for which his bound is `(7 + 56u) u` with
/// `u = 2^-53`; this is more than twice that. Positions are promoted `f32`
/// values, so no product of differences underflows.
const PLANE_SIDE_ERRBOUND: f64 = 8.0 * f64::EPSILON;

impl Plane {
    fn new(corners: [[f64; 3]; 3]) -> Self {
        let [a, b, c] = corners;
        let axis = (0..3)
            .find(|&axis| a[axis] == b[axis] && b[axis] == c[axis])
            .map(|axis| {
                let (u, v) = ((axis + 1) % 3, (axis + 2) % 3);
                (axis, orient2d([a[u], a[v]], [b[u], b[v]], [c[u], c[v]]))
            });
        let (ab, ac) = (sub(b, a), sub(c, a));
        let products = |i: usize, j: usize| (ab[i] * ac[j], ab[j] * ac[i]);
        let [(x0, x1), (y0, y1), (z0, z1)] = [products(1, 2), products(2, 0), products(0, 1)];
        Self {
            corners,
            axis,
            normal: [x0 - x1, y0 - y1, z0 - z1],
            magnitude: [
                x0.abs() + x1.abs(),
                y0.abs() + y1.abs(),
                z0.abs() + z1.abs(),
            ],
        }
    }

    /// Axes of an exact projection that keeps the triangle nondegenerate,
    /// and the triangle's winding there.
    fn projection(&self) -> ((usize, usize), Orientation) {
        match self.axis {
            Some((axis, winding)) => (((axis + 1) % 3, (axis + 2) % 3), winding),
            None => {
                let (u, v) = triangle_projection(&self.corners);
                let [a, b, c] = self.corners.map(|point| [point[u], point[v]]);
                ((u, v), orient2d(a, b, c))
            }
        }
    }

    /// Exact side of `point`; a corner of the triangle is on its own plane.
    fn side(&self, point: [f64; 3]) -> Orientation3d {
        let [a, b, c] = self.corners;
        if point == a || point == b || point == c {
            return Orientation3d::Coplanar;
        }
        let Some((axis, winding)) = self.axis else {
            let offset = sub(point, a);
            let det = (0..3).map(|i| self.normal[i] * offset[i]).sum::<f64>();
            let bound = PLANE_SIDE_ERRBOUND
                * (0..3)
                    .map(|i| self.magnitude[i] * offset[i].abs())
                    .sum::<f64>();
            if bound.is_normal() {
                if det > bound {
                    return Orientation3d::Above;
                }
                if -det > bound {
                    return Orientation3d::Below;
                }
            }
            return orient3d(a, b, c, point);
        };
        match (winding, point[axis].partial_cmp(&a[axis])) {
            (Orientation::Ccw, Some(core::cmp::Ordering::Greater))
            | (Orientation::Cw, Some(core::cmp::Ordering::Less)) => Orientation3d::Above,
            (Orientation::Ccw, Some(core::cmp::Ordering::Less))
            | (Orientation::Cw, Some(core::cmp::Ordering::Greater)) => Orientation3d::Below,
            _ => Orientation3d::Coplanar,
        }
    }
}

/// Axes of an exact projection that keeps the triangle nondegenerate.
fn triangle_projection(triangle: &[[f64; 3]; 3]) -> (usize, usize) {
    let normal = cross(sub(triangle[1], triangle[0]), sub(triangle[2], triangle[0]));
    let preferred = projection_axes(normal);
    // The rounded normal only ranks the axes; accept the first projection
    // whose exact orientation is nonzero.
    [preferred, (1, 2), (2, 0), (0, 1)]
        .into_iter()
        .find(|&(u, v)| {
            orient2d(
                [triangle[0][u], triangle[0][v]],
                [triangle[1][u], triangle[1][v]],
                [triangle[2][u], triangle[2][v]],
            ) != Orientation::Collinear
        })
        .unwrap_or(preferred)
}

/// The two axes kept when dropping the dominant component of `normal`.
fn projection_axes(normal: [f64; 3]) -> (usize, usize) {
    let abs = normal.map(f64::abs);
    if abs[0] >= abs[1] && abs[0] >= abs[2] {
        (1, 2)
    } else if abs[1] >= abs[2] {
        (2, 0)
    } else {
        (0, 1)
    }
}

#[cfg(test)]
pub(super) mod tests {
    use alloc::vec::Vec;

    use exedra_mesh::{FaceTriangulation, Mesh, MeshBuilder};
    use exedra_testkit::{box_at, map_positions};

    use super::super::{
        BooleanDiagnostics, BooleanError, BooleanFailureKind, BooleanOp, BooleanParams,
        BooleanScratch, MeshSide, boolean_mesh,
    };
    use super::{
        BooleanOperandIssue, Meeting, Orientation, Orientation3d, Plane, meet, orient2d,
        segment_contact, sheets_cross,
    };

    /// Whether the pair alone decides that the triangles cross.
    fn triangles_cross(left: &Plane, right: &Plane) -> bool {
        matches!(meet(left, right), Meeting::Cross)
    }

    fn polygons(points: &[[f32; 3]], faces: &[&[u32]]) -> Mesh {
        let mut builder = MeshBuilder::new();
        for &point in points {
            builder.push_vertex(point);
        }
        for face in faces {
            builder.add_face(face).expect("valid face");
        }
        builder.build().expect("valid mesh").mesh
    }

    const CUBE_FACES: [&[u32]; 6] = [
        &[0, 3, 2, 1],
        &[4, 5, 6, 7],
        &[0, 1, 5, 4],
        &[1, 2, 6, 5],
        &[2, 3, 7, 6],
        &[3, 0, 4, 7],
    ];

    fn cube_points(origin: [f32; 3]) -> Vec<[f32; 3]> {
        [0.0, 1.0]
            .into_iter()
            .flat_map(|z| {
                [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]]
                    .map(|[x, y]| [origin[0] + x, origin[1] + y, origin[2] + z])
            })
            .collect()
    }

    fn refusal(a: &Mesh, strategy: FaceTriangulation) -> (BooleanOperandIssue, BooleanDiagnostics) {
        let mut diagnostics = BooleanDiagnostics::default();
        let error = boolean_mesh(
            a,
            &box_at([0.5; 3], [0.5; 3]),
            BooleanOp::Union,
            BooleanParams::new(strategy),
            &mut BooleanScratch::new(),
            &mut diagnostics,
        )
        .expect_err("invalid operand");
        let BooleanError::InvalidOperand {
            side: MeshSide::A,
            issue,
        } = error
        else {
            panic!("expected an operand refusal, got {error}");
        };
        (issue, diagnostics)
    }

    #[test]
    fn open_operand_is_refused_as_non_manifold_input() {
        let mut faces = CUBE_FACES.to_vec();
        faces.pop();
        let (issue, diagnostics) = refusal(
            &polygons(&cube_points([0.0; 3]), &faces),
            FaceTriangulation::Robust,
        );
        assert_eq!(
            issue,
            BooleanOperandIssue::OpenBoundary { boundary_edges: 4 }
        );
        assert_eq!(
            diagnostics.count_of(BooleanFailureKind::NonManifoldInput),
            1
        );
        assert_eq!(
            diagnostics.count_of(BooleanFailureKind::InternalInvariantViolation),
            0
        );
    }

    #[test]
    fn overlapping_shells_are_refused_as_self_intersection() {
        let mut points = cube_points([0.0; 3]);
        points.extend(cube_points([0.5, 0.25, 0.125]));
        let faces: Vec<Vec<u32>> = CUBE_FACES
            .iter()
            .flat_map(|face| [face.to_vec(), face.iter().map(|v| v + 8).collect()])
            .collect();
        let faces: Vec<&[u32]> = faces.iter().map(Vec::as_slice).collect();
        let (issue, diagnostics) = refusal(&polygons(&points, &faces), FaceTriangulation::Robust);
        assert!(matches!(
            issue,
            BooleanOperandIssue::SelfIntersection { .. }
        ));
        assert_eq!(
            diagnostics.count_of(BooleanFailureKind::SelfIntersectionDetected),
            1
        );
    }

    /// Two closed shells in one mesh; `second` is placed by `offset`.
    fn two_shells(second: &Mesh, offset: [f32; 3]) -> Mesh {
        let mut points = cube_points([0.0; 3]);
        let first_count = u32::try_from(points.len()).expect("small");
        let ids: Vec<_> = second.vertices().collect();
        points.extend(ids.iter().map(|&vertex| {
            let p = second.vertex_position(vertex).expect("position");
            [p[0] + offset[0], p[1] + offset[1], p[2] + offset[2]]
        }));
        let mut faces: Vec<Vec<u32>> = CUBE_FACES.iter().map(|face| face.to_vec()).collect();
        for face in second.faces() {
            faces.push(
                second
                    .face_loop(face)
                    .map(|half_edge| {
                        let vertex = second.to_vertex(half_edge).expect("corner");
                        first_count
                            + u32::try_from(ids.iter().position(|&v| v == vertex).expect("live"))
                                .expect("small")
                    })
                    .collect(),
            );
        }
        let faces: Vec<&[u32]> = faces.iter().map(Vec::as_slice).collect();
        polygons(&points, &faces)
    }

    fn tetrahedron(apex: [f32; 3]) -> Mesh {
        polygons(
            &[apex, [0.0, 0.0, 0.0], [1.0, 0.0, 0.5], [0.0, 0.0, 1.0]],
            &[&[0, 1, 2], &[0, 2, 3], &[0, 3, 1], &[1, 3, 2]],
        )
    }

    #[test]
    fn self_touching_operands_are_accepted() {
        let cube = polygons(&cube_points([0.0; 3]), &CUBE_FACES);
        let touching = [
            // At a shared corner position.
            two_shells(&cube, [1.0; 3]),
            // Along an edge.
            two_shells(&cube, [1.0, 1.0, 0.0]),
            // Face to face.
            two_shells(&cube, [1.0, 0.0, 0.0]),
            // A corner pressed into the middle of a face.
            two_shells(&tetrahedron([0.0, -0.5, 0.0]), [0.4, 1.5, 0.3]),
            // An edge lying across a face.
            two_shells(
                &polygons(
                    &[
                        [0.0, 0.0, 0.0],
                        [0.0, 0.0, 1.0],
                        [-0.5, 0.5, 0.5],
                        [0.5, 0.5, 0.5],
                    ],
                    &[&[0, 2, 1], &[0, 1, 3], &[1, 2, 3], &[0, 3, 2]],
                ),
                [0.5, 1.0, 0.0],
            ),
        ];
        for (index, operand) in touching.iter().enumerate() {
            let mut diagnostics = BooleanDiagnostics::default();
            let result = boolean_mesh(
                operand,
                &box_at([0.5; 3], [0.25; 3]),
                BooleanOp::Difference,
                BooleanParams::new(FaceTriangulation::Robust),
                &mut BooleanScratch::new(),
                &mut diagnostics,
            );
            assert!(
                !matches!(result, Err(BooleanError::InvalidOperand { .. })),
                "contact {index}: {:?}",
                result.err()
            );
            let output = result.unwrap_or_else(|error| panic!("contact {index}: {error}"));
            assert!(output.mesh.validate_deep().is_empty(), "contact {index}");
        }
    }

    fn square(half: f32, z: f32) -> [[f32; 3]; 4] {
        [[-half, -half], [half, -half], [half, half], [-half, half]].map(|[x, y]| [x, y, z])
    }

    /// Appends the box over `[-1, 1]^2` between the first and last of
    /// `levels`, its side walls split at the levels between, with its own
    /// vertices.
    fn add_tower(points: &mut Vec<[f32; 3]>, faces: &mut Vec<Vec<u32>>, levels: &[f32]) {
        let base = u32::try_from(points.len()).expect("small");
        for &z in levels {
            points.extend(square(1.0, z));
        }
        let top = base + 4 * (u32::try_from(levels.len()).expect("small") - 1);
        faces.push(alloc::vec![base, base + 3, base + 2, base + 1]);
        faces.push(alloc::vec![top, top + 1, top + 2, top + 3]);
        for level in (base..top).step_by(4) {
            for i in 0..4 {
                let j = (i + 1) % 4;
                faces.push(alloc::vec![
                    level + i,
                    level + j,
                    level + 4 + j,
                    level + 4 + i
                ]);
            }
        }
    }

    /// The box `[-2, 2]^2 x [-1, 1]` and an independently indexed box
    /// `[-1, 1]^2 x [0, 2]` in one mesh. The second's side walls are split at
    /// `z = 1`, so they pass through the first's top face exactly along their
    /// own edges: no triangle of either crosses the other's plane on its own.
    pub(in crate::boolean) fn boxes_crossing_along_edges() -> Mesh {
        let mut points: Vec<[f32; 3]> = Vec::new();
        points.extend(square(2.0, -1.0));
        points.extend(square(2.0, 1.0));
        let mut faces: Vec<Vec<u32>> = CUBE_FACES.iter().map(|face| face.to_vec()).collect();
        add_tower(&mut points, &mut faces, &[0.0, 1.0, 2.0]);
        let faces: Vec<&[u32]> = faces.iter().map(Vec::as_slice).collect();
        polygons(&points, &faces)
    }

    /// The box `[-2, 2]^2 x [-1, 1]` with its top split into a 3 x 3 grid at
    /// `x, y = -1, 1`, plus a tower over the middle cell between `levels`.
    fn gridded_box_with_tower(levels: &[f32]) -> Mesh {
        const STOPS: [f32; 4] = [-2.0, -1.0, 1.0, 2.0];
        let mut points: Vec<[f32; 3]> = square(2.0, -1.0).to_vec();
        for y in STOPS {
            points.extend(STOPS.map(|x| [x, y, 1.0]));
        }
        let grid = |i: u32, j: u32| 4 + 4 * j + i;
        let mut faces: Vec<Vec<u32>> = alloc::vec![alloc::vec![0, 3, 2, 1]];
        for j in 0..3 {
            for i in 0..3 {
                faces.push(alloc::vec![
                    grid(i, j),
                    grid(i + 1, j),
                    grid(i + 1, j + 1),
                    grid(i, j + 1)
                ]);
            }
        }
        // Side walls: two bottom corners, then the top rim back along the side.
        for (bottom, rim) in [
            ([0, 1], [grid(3, 0), grid(2, 0), grid(1, 0), grid(0, 0)]),
            ([1, 2], [grid(3, 3), grid(3, 2), grid(3, 1), grid(3, 0)]),
            ([2, 3], [grid(0, 3), grid(1, 3), grid(2, 3), grid(3, 3)]),
            ([3, 0], [grid(0, 0), grid(0, 1), grid(0, 2), grid(0, 3)]),
        ] {
            faces.push(bottom.into_iter().chain(rim).collect());
        }
        add_tower(&mut points, &mut faces, levels);
        let faces: Vec<&[u32]> = faces.iter().map(Vec::as_slice).collect();
        polygons(&points, &faces)
    }

    #[test]
    fn crossing_along_edges_is_refused() {
        // Walls passing through a face along their own edges, and walls
        // passing through a gridded face along edges of both.
        for crossing in [
            boxes_crossing_along_edges(),
            gridded_box_with_tower(&[0.0, 1.0, 2.0]),
        ] {
            // A tool cutting through the line where the walls pass the top.
            let tool = box_at([0.5; 3], [1.0, 0.0, 1.0]);
            let mut diagnostics = BooleanDiagnostics::default();
            let result = boolean_mesh(
                &crossing,
                &tool,
                BooleanOp::Union,
                BooleanParams::new(FaceTriangulation::Robust),
                &mut BooleanScratch::new(),
                &mut diagnostics,
            );
            assert!(
                matches!(
                    result,
                    Err(BooleanError::InvalidOperand {
                        side: MeshSide::A,
                        issue: BooleanOperandIssue::SelfIntersection { .. },
                    })
                ),
                "{:?}",
                result.map(|output| output.stats)
            );
        }
    }

    #[test]
    fn towers_standing_on_a_face_touch_it() {
        // The same towers standing on the top instead: bottoms pressed
        // against it, walls rising from edges that lie in it or along its
        // grid. Each wall's other side is the pressed bottom, outside the
        // lower solid as the wall is.
        let mut points: Vec<[f32; 3]> = Vec::new();
        points.extend(square(2.0, -1.0));
        points.extend(square(2.0, 1.0));
        let mut faces: Vec<Vec<u32>> = CUBE_FACES.iter().map(|face| face.to_vec()).collect();
        add_tower(&mut points, &mut faces, &[1.0, 2.0]);
        let faces: Vec<&[u32]> = faces.iter().map(Vec::as_slice).collect();
        for (index, standing) in [
            polygons(&points, &faces),
            gridded_box_with_tower(&[1.0, 2.0]),
        ]
        .iter()
        .enumerate()
        {
            let tool = box_at([0.5; 3], [1.0, 0.0, 1.0]);
            let result = boolean_mesh(
                standing,
                &tool,
                BooleanOp::Difference,
                BooleanParams::new(FaceTriangulation::Robust),
                &mut BooleanScratch::new(),
                &mut BooleanDiagnostics::default(),
            );
            assert!(
                !matches!(result, Err(BooleanError::InvalidOperand { .. })),
                "tower {index}: {:?}",
                result.err()
            );
        }
    }

    /// A pyramid over a regular `sides`-gon: every side triangle meets the
    /// apex.
    fn pyramid(sides: u32) -> Mesh {
        let mut points: Vec<[f32; 3]> = (0..sides)
            .map(|i| {
                let angle = core::f32::consts::TAU * i as f32 / sides as f32;
                let (sin, cos) = (libm::sinf(angle), libm::cosf(angle));
                [cos, sin, 0.0]
            })
            .collect();
        points.push([0.0, 0.0, 1.0]);
        let mut faces: Vec<Vec<u32>> = (0..sides)
            .map(|i| alloc::vec![i, (i + 1) % sides, sides])
            .collect();
        faces.push((0..sides).rev().collect());
        let faces: Vec<&[u32]> = faces.iter().map(Vec::as_slice).collect();
        polygons(&points, &faces)
    }

    #[test]
    fn shared_fans_are_walked_once() {
        // Every side of a pyramid meets the apex. With all of them reached,
        // the apex fan is walked once rather than once per side: `sides`
        // steps there and three around each base corner.
        let reached_all = |mesh: &Mesh| {
            let mut reached = super::super::slot_table::SlotTable::default();
            for face in mesh.faces() {
                reached.insert(face.index(), ());
            }
            reached
        };
        for sides in [16, 256] {
            let apex = pyramid(sides);
            assert_eq!(
                super::check_topology(&apex, &reached_all(&apex)),
                Ok(4 * sides as usize)
            );
        }
        // A second fan at a vertex is still found from its own corners: two
        // tetrahedra sharing only their apex.
        let below = [[1.0, 0.0, -1.0], [0.0, 1.0, -1.0], [-1.0, -1.0, -1.0]];
        let above = below.map(|[x, y, z]| [x, y, -z]);
        let mut builder = MeshBuilder::new();
        builder.push_vertex([0.0; 3]);
        for point in below.into_iter().chain(above) {
            builder.push_vertex(point);
        }
        for face in [
            [0, 2, 1],
            [0, 3, 2],
            [0, 1, 3],
            [1, 2, 3],
            [0, 4, 5],
            [0, 5, 6],
            [0, 6, 4],
            [4, 6, 5],
        ] {
            builder.add_face(&face).expect("valid face");
        }
        let pinched = builder.build().expect("the builder admits a pinch").mesh;
        assert!(matches!(
            super::check_topology(&pinched, &reached_all(&pinched)),
            Err(BooleanOperandIssue::NonManifoldVertex { .. })
        ));
    }

    #[test]
    fn inside_out_operand_is_refused() {
        let inverted = map_positions(&box_at([1.0; 3], [0.0; 3]), |[x, y, z]| [-x, y, z]);
        let (issue, diagnostics) = refusal(&inverted, FaceTriangulation::Robust);
        assert_eq!(issue, BooleanOperandIssue::NonPositiveVolume);
        assert_eq!(diagnostics.count_of(BooleanFailureKind::InvertedInput), 1);
    }

    #[test]
    fn non_finite_and_flat_operands_are_refused() {
        let mut points = cube_points([0.0; 3]);
        points[6][2] = f32::NAN;
        let (issue, _) = refusal(&polygons(&points, &CUBE_FACES), FaceTriangulation::Robust);
        assert!(matches!(
            issue,
            BooleanOperandIssue::NonFinitePosition { .. }
        ));

        // A tetrahedron flattened into its base plane has four zero-area faces.
        let flat = polygons(
            &[
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                [2.0, 2.0, 0.0],
            ],
            &[&[0, 2, 1], &[0, 1, 3], &[1, 2, 3], &[2, 0, 3]],
        );
        let (issue, diagnostics) = refusal(&flat, FaceTriangulation::Robust);
        assert!(matches!(
            issue,
            BooleanOperandIssue::NonPositiveVolume | BooleanOperandIssue::SelfIntersection { .. }
        ));
        assert!(!diagnostics.is_clean());
    }

    #[test]
    fn concave_face_is_fan_unsafe_but_robust() {
        // An L-shaped prism: its caps are concave hexagons whose fan from the
        // first corner folds over the reflex corner.
        let outline = [
            [0.0, 0.0],
            [2.0, 0.0],
            [2.0, 1.0],
            [1.0, 1.0],
            [1.0, 2.0],
            [0.0, 2.0],
        ];
        let mut points: Vec<[f32; 3]> = outline.iter().map(|&[x, y]| [x, y, 0.0]).collect();
        points.extend(outline.iter().map(|&[x, y]| [x, y, 1.0]));
        // Start the bottom loop at the reflex corner's neighbour so its fan folds.
        let bottom: Vec<u32> = [2, 1, 0, 5, 4, 3].to_vec();
        let top: Vec<u32> = [8, 9, 10, 11, 6, 7].to_vec();
        let mut faces: Vec<Vec<u32>> = alloc::vec![bottom, top];
        for i in 0..6_u32 {
            let j = (i + 1) % 6;
            faces.push(alloc::vec![i, j, j + 6, i + 6]);
        }
        let faces: Vec<&[u32]> = faces.iter().map(Vec::as_slice).collect();
        let prism = polygons(&points, &faces);
        let (issue, diagnostics) = refusal(&prism, FaceTriangulation::Fan);
        assert!(matches!(issue, BooleanOperandIssue::FanUnsafeFace { .. }));
        assert_eq!(
            diagnostics.count_of(BooleanFailureKind::UnsupportedTriangulation),
            1
        );
        let mut diagnostics = BooleanDiagnostics::default();
        boolean_mesh(
            &prism,
            &box_at([0.5; 3], [0.5; 3]),
            BooleanOp::Union,
            BooleanParams::new(FaceTriangulation::Robust),
            &mut BooleanScratch::new(),
            &mut diagnostics,
        )
        .expect("robust enumeration tiles concave faces");
    }

    #[test]
    fn only_interior_contact_counts_as_crossing() {
        let base = [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]];
        // Shared edge, bent upwards.
        assert!(!triangles_cross(
            &Plane::new(base),
            &Plane::new([[1.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.5, -0.5, 1.0]])
        ));
        // Shared edge folded back in the plane: opposite facing, a fin.
        assert!(!triangles_cross(
            &Plane::new(base),
            &Plane::new([[1.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.25, 0.25, 0.0]])
        ));
        // Same facing, overlapping in the plane.
        assert!(triangles_cross(
            &Plane::new(base),
            &Plane::new([[0.25, 0.25, 0.0], [1.25, 0.25, 0.0], [0.25, 1.25, 0.0]])
        ));
        // Same facing, touching along an edge line only.
        assert!(!triangles_cross(
            &Plane::new(base),
            &Plane::new([[1.0, 0.0, 0.0], [1.0, 1.0, 0.0], [0.0, 1.0, 0.0]])
        ));
        // A shared corner with the other triangle passing through.
        assert!(triangles_cross(
            &Plane::new(base),
            &Plane::new([[0.0, 0.0, 0.0], [0.5, 0.25, -1.0], [0.5, 0.25, 1.0]])
        ));
        // A corner touching the face interior, and an edge lying on it.
        assert!(!triangles_cross(
            &Plane::new(base),
            &Plane::new([[0.25, 0.25, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 1.0]])
        ));
        assert!(!triangles_cross(
            &Plane::new(base),
            &Plane::new([[0.1, 0.1, 0.0], [0.6, 0.1, 0.0], [0.3, 0.3, 1.0]])
        ));
        // Edges crossing at one point.
        assert!(!triangles_cross(
            &Plane::new(base),
            &Plane::new([[0.5, -0.5, 0.0], [0.5, 0.25, 0.0], [0.5, -0.5, 1.0]])
        ));
        // Plain transversal crossing, and parallel planes.
        assert!(triangles_cross(
            &Plane::new(base),
            &Plane::new([[0.2, 0.2, -1.0], [0.2, 0.2, 1.0], [2.0, 2.0, 0.5]])
        ));
        assert!(!triangles_cross(
            &Plane::new(base),
            &Plane::new([[0.0, 0.0, 1.0], [1.0, 0.0, 1.0], [0.0, 1.0, 1.0]])
        ));
    }

    #[test]
    fn sheets_cross_when_wings_leave_on_both_sides_of_the_solid() {
        let wing = |apex: [f64; 3]| ([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], apex], apex);
        let flipped = |apex: [f64; 3]| ([[1.0, 0.0, 0.0], [0.0, 0.0, 0.0], apex], apex);
        // A face through whose interior the x axis runs, facing +z.
        let face = Plane::new([[-1.0, -1.0, 0.0], [2.0, -1.0, 0.0], [0.5, 2.0, 0.0]]);
        let flat = |wings| sheets_cross(&face, None, wings);
        assert!(flat([wing([0.5, 1.0, 1.0]), wing([0.5, -1.0, -1.0])]));
        assert!(!flat([wing([0.5, 1.0, 1.0]), wing([0.5, -1.0, 1.0])]));
        assert!(!flat([wing([0.5, 1.0, -1.0]), wing([0.5, -1.0, -1.0])]));
        // A wing pressed against the face: facing away, outside the solid
        // below; facing the same way, overlapping it.
        assert!(!flat([wing([0.5, 1.0, 1.0]), flipped([0.5, 1.0, 0.0])]));
        assert!(flat([wing([0.5, 1.0, -1.0]), flipped([0.5, 1.0, 0.0])]));
        assert!(flat([wing([0.5, 1.0, 1.0]), wing([0.5, 1.0, 0.0])]));

        // The face's edge along the x axis, bent down to a convex edge of the
        // solid occupying y > 0, z < 0.
        let top = Plane::new([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.5, 1.0, 0.0]]);
        let side = Plane::new([[1.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.5, 0.0, -1.0]]);
        let convex = |wings| sheets_cross(&top, Some((&side, [0.5, 0.0, -1.0])), wings);
        assert!(convex([wing([0.5, 1.0, -1.0]), wing([0.5, -1.0, 1.0])]));
        assert!(!convex([wing([0.5, -1.0, 1.0]), wing([0.5, 1.0, 1.0])]));
        assert!(!convex([wing([0.5, -1.0, -1.0]), wing([0.5, 1.0, 1.0])]));
        // Pressed against the side from outside, and folded into the solid.
        assert!(!convex([wing([0.5, 1.0, 1.0]), wing([0.5, 0.0, -1.0])]));
        assert!(convex([wing([0.5, 1.0, -0.5]), wing([0.5, 0.0, -1.0])]));

        // Bent up instead: a reflex edge, solid everywhere but y > 0, z > 0.
        let wall = Plane::new([[1.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.5, 0.0, 1.0]]);
        let reflex = |wings| sheets_cross(&top, Some((&wall, [0.5, 0.0, 1.0])), wings);
        assert!(reflex([wing([0.5, 1.0, 1.0]), wing([0.5, -1.0, 1.0])]));
        assert!(!reflex([wing([0.5, -1.0, 1.0]), wing([0.5, -1.0, -1.0])]));
        assert!(!reflex([wing([0.5, 1.0, 2.0]), wing([0.5, 2.0, 1.0])]));
    }

    #[test]
    fn segment_contact_agrees_with_sampling() {
        // Small integer coordinates make collinear and touching cases common.
        // Crossings of the segment with an edge line fall on multiples of
        // 1/4096 of its length or coarser, so midpoints of 8192 steps find
        // every interior overlap.
        let mut state = 0x9E37_79B9_7F4A_7C15_u64;
        let mut next = || {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            (state >> 33) % 5
        };
        #[expect(clippy::cast_precision_loss, reason = "small integers")]
        let mut point = || [next() as f64, next() as f64];
        let (mut through, mut along) = (0, 0);
        for case in 0..300 {
            let triangle: [[f64; 2]; 3] = core::array::from_fn(|_| point());
            let winding = orient2d(triangle[0], triangle[1], triangle[2]);
            let (from, to) = (point(), point());
            if winding == Orientation::Collinear || from == to {
                continue;
            }
            // Alternate an axis plane and a tilted one.
            let lift = |[x, y]: [f64; 2]| {
                if case % 2 == 0 {
                    [x, y, 0.0]
                } else {
                    [x, y, x - 2.0 * y]
                }
            };
            let face = Plane::new(triangle.map(lift));
            let found = segment_contact(&face, lift(from), lift(to));
            let inside = (0..8192).any(|step| {
                let t = (f64::from(step) + 0.5) / 8192.0;
                let p = [
                    from[0] + t * (to[0] - from[0]),
                    from[1] + t * (to[1] - from[1]),
                ];
                (0..3).all(|k| orient2d(triangle[k], triangle[(k + 1) % 3], p) == winding)
            });
            let on_edge = (0..3).find(|&k| {
                let (a, b) = (triangle[k], triangle[(k + 1) % 3]);
                orient2d(a, b, from) == Orientation::Collinear
                    && orient2d(a, b, to) == Orientation::Collinear
                    && super::spans_overlap([a, b], [from, to])
            });
            let expected = if inside {
                Some(None)
            } else {
                on_edge.map(Some)
            };
            assert_eq!(found, expected, "{triangle:?} {from:?} {to:?}");
            through += usize::from(inside);
            along += usize::from(on_edge.is_some());
        }
        assert!(
            through > 20 && along > 2,
            "{through} through, {along} along"
        );
    }

    #[test]
    fn crossing_agrees_with_sampled_segment_overlap() {
        // Random non-coplanar pairs: compare against overlap of the two
        // plane-line segments computed in f64, skipping near-ties.
        let mut state = 0x9E37_79B9_7F4A_7C15_u64;
        let mut next = || {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            (state >> 11) as f64 / (1_u64 << 53) as f64 * 2.0 - 1.0
        };
        let mut checked = 0;
        for _ in 0..20_000 {
            let left: [[f64; 3]; 3] = core::array::from_fn(|_| [next(), next(), next()]);
            let right: [[f64; 3]; 3] = core::array::from_fn(|_| [next(), next(), next()]);
            let Some(overlap) = segment_overlap(&left, &right) else {
                continue;
            };
            if overlap.abs() < 1e-9 {
                continue;
            }
            checked += 1;
            assert_eq!(
                triangles_cross(&Plane::new(left), &Plane::new(right)),
                overlap > 0.0,
                "{left:?} {right:?} overlap {overlap}"
            );
        }
        assert!(checked > 1000, "only {checked} decisive pairs");
    }

    #[test]
    fn plane_side_agrees_with_orient3d_near_the_plane() {
        use exedra_math::predicates::orient3d;
        let mut state = 0x2545_F491_4F6C_DD1D_u64;
        let mut next = || {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            (state >> 11) as f64 / (1_u64 << 53) as f64 * 2.0 - 1.0
        };
        #[expect(clippy::cast_possible_truncation, reason = "operands store f32")]
        let round = |p: [f64; 3]| p.map(|x| f64::from(x as f32));
        let mut decided = [0_usize; 3];
        for _ in 0..20_000 {
            let corners: [[f64; 3]; 3] = core::array::from_fn(|_| round([next(), next(), next()]));
            let plane = Plane::new(corners);
            // Points on the plane before rounding, so many land within a few
            // ulps of it on either side or exactly on it.
            let (s, t) = (next(), next());
            let [a, b, c] = corners;
            let point = round(core::array::from_fn(|i| {
                a[i] + s * (b[i] - a[i]) + t * (c[i] - a[i])
            }));
            let expected = orient3d(a, b, c, point);
            assert_eq!(plane.side(point), expected, "{corners:?} {point:?}");
            decided[match expected {
                Orientation3d::Above => 0,
                Orientation3d::Below => 1,
                Orientation3d::Coplanar => 2,
            }] += 1;
        }
        assert!(
            decided[..2].iter().all(|&count| count > 1000),
            "{decided:?}"
        );
        // Exactly coplanar points off the corners, on a tilted integer plane.
        let corners = [[0.0, 0.0, 1.0], [3.0, 1.0, 2.0], [1.0, 4.0, -1.0]];
        let plane = Plane::new(corners);
        for (s, t) in [(2.0, -1.0), (-3.0, 5.0), (0.5, 0.25)] {
            let [a, b, c] = corners;
            let point = core::array::from_fn(|i| a[i] + s * (b[i] - a[i]) + t * (c[i] - a[i]));
            assert_eq!(plane.side(point), Orientation3d::Coplanar);
        }
    }

    /// Signed overlap length of the two triangles' plane-line segments, or
    /// `None` when either misses the other's plane.
    fn segment_overlap(left: &[[f64; 3]; 3], right: &[[f64; 3]; 3]) -> Option<f64> {
        use exedra_math::{cross, dot, sub};
        let normal = |t: &[[f64; 3]; 3]| cross(sub(t[1], t[0]), sub(t[2], t[0]));
        let (n_left, n_right) = (normal(left), normal(right));
        let direction = cross(n_left, n_right);
        let interval = |t: &[[f64; 3]; 3], n: [f64; 3], origin: [f64; 3]| {
            let d = t.map(|p| dot(n, sub(p, origin)));
            let mut ends = Vec::new();
            for i in 0..3 {
                let j = (i + 1) % 3;
                if (d[i] < 0.0) != (d[j] < 0.0) {
                    let s = d[i] / (d[i] - d[j]);
                    let p: [f64; 3] = core::array::from_fn(|k| t[i][k] + s * (t[j][k] - t[i][k]));
                    ends.push(dot(p, direction));
                }
            }
            (ends.len() == 2).then(|| (ends[0].min(ends[1]), ends[0].max(ends[1])))
        };
        let (a0, a1) = interval(left, n_right, right[0])?;
        let (b0, b1) = interval(right, n_left, left[0])?;
        Some((a1.min(b1) - a0.max(b0)) / dot(direction, direction).sqrt())
    }
}
