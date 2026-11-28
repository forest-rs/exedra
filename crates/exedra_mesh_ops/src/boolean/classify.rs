// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Patch classification: which side of the other mesh each face patch
//! lies on.
//!
//! After splitting, the intersection curves are real edge chains on both
//! meshes, so patches are purely topological: connected face regions
//! bounded by cut edges. Classification floods faces across shared edges
//! (never crossing a cut edge), then decides Inside/Outside per patch by
//! exact ray parity against the other mesh — a segment-triangle test built
//! entirely from [`exedra_math::predicates::orient3d`] signs over
//! exactly promoted coordinates. Rays that graze anything retry with the
//! next direction from a fixed, documented set; only if every direction
//! degenerates does the patch classify as [`PatchSide::Suspect`]. A ray
//! endpoint lying on a triangle's supporting plane but exactly outside
//! the triangle is a miss, not a graze — split meshes carry whole fans of
//! triangles exactly in the cut planes, and sample points on those planes
//! would otherwise never classify.
//!
//! Coplanar face-on-face contact regions (recorded before splitting by
//! [`super::coplanar::collect_coplanar_contacts`]) cannot be ray-classified — their
//! sample points lie exactly on the other mesh — so they classify first,
//! by exact 2D containment of the patch faces in the counterpart face
//! polygons: such patches become [`PatchSide::Boundary`] carrying the
//! outward-normal agreement the stitch selection table consumes. Cut vertices
//! retain their opposing source-edge carriers, so realizing them as f32 does
//! not erase proven incidence on a contact polygon's boundary.
//!
//! Suspicion is typed, never guessed: a patch is suspect when its cut
//! network is provably incomplete (a graph edge attributed to one of its
//! faces neither materialized as a mesh edge nor split the face — the
//! splitting stage deferred it), when a coplanar contact region is not
//! cleanly separated from its surroundings, or when ray classification
//! exhausts its direction set. Suspect patches poison the boolean op
//! downstream rather than silently producing wrong geometry.
//!
//! Determinism: faces flood in ascending index order, patches emerge in
//! ascending lowest-face order (mesh A before mesh B), sample points and
//! ray directions derive from fixed rules, and every geometric sign is
//! exact.

use alloc::vec::Vec;
use core::cell::OnceCell;

use exedra_math::predicates::{Orientation, Orientation3d, orient2d, orient3d};
use hashbrown::{HashMap, HashSet};

use super::coplanar::{
    CoplanarContact, Placement, dominant_axis, place_point_in_polygon, project_point,
};
use super::diag::{BooleanDiagnostic, BooleanDiagnostics, BooleanFailureKind};
use super::graph::IntersectionGraph;
use super::slot_table::SlotTable;
use super::split::{MeshSide, MeshSplitOutcome};
use exedra_math::{narrow, promote};
use exedra_mesh::{CornerId, FaceId, FaceTriangulation, Mesh, VertexId};

/// Which side of the other mesh a patch lies on.
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
pub enum PatchSide {
    /// The patch lies inside the other mesh's volume.
    Inside,
    /// The patch lies outside the other mesh's volume.
    Outside,
    /// The patch lies exactly on the other mesh's boundary: a coplanar
    /// face-on-face contact region.
    Boundary {
        /// True when the operands' outward normals oppose across the
        /// contact (typical touching solids); false when they agree
        /// (flush overlapping boundaries).
        opposed: bool,
    },
    /// The patch could not be classified soundly (incomplete cut network,
    /// an uncarved coplanar contact, or exhausted ray directions); typed
    /// poison for downstream stages.
    Suspect,
}

/// One connected face patch of one mesh, bounded by cut edges.
#[derive(Clone, Debug, PartialEq)]
pub struct Patch {
    /// Which operand mesh the patch belongs to.
    pub mesh: MeshSide,
    /// Patch faces, ascending by index.
    pub faces: Vec<FaceId>,
    /// Classified side relative to the other mesh.
    pub side: PatchSide,
}

/// Deterministic classification counters.
#[derive(Copy, Clone, Debug, Default, Eq, PartialEq)]
pub struct ClassifyStats {
    /// Patches found on mesh A.
    pub patches_a: u64,
    /// Patches found on mesh B.
    pub patches_b: u64,
    /// Ray-parity tests performed.
    pub ray_tests: u64,
    /// Ray directions retried due to degeneracy.
    pub ray_retries: u64,
    /// Patches classified suspect.
    pub suspect_patches: u64,
}

/// The classification of both meshes' patches.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PatchClassification {
    /// All patches: mesh A's first, then mesh B's, each in ascending
    /// lowest-face order.
    pub patches: Vec<Patch>,
    /// Classification counters.
    pub stats: ClassifyStats,
}

impl PatchClassification {
    /// Iterates the patches of one mesh side.
    pub fn of(&self, side: MeshSide) -> impl Iterator<Item = &Patch> {
        self.patches.iter().filter(move |p| p.mesh == side)
    }

    /// True when any patch is suspect.
    #[must_use]
    pub fn any_suspect(&self) -> bool {
        self.patches.iter().any(|p| p.side == PatchSide::Suspect)
    }
}

/// Classifies the split meshes' patches against each other.
///
/// Both meshes must already be split along `graph` (the outcomes carry the
/// materialized cut vertices). `contacts` are the coplanar face-on-face
/// contacts recorded on the pre-split meshes by
/// [`super::coplanar::collect_coplanar_contacts`] (pass an empty slice when no
/// coplanar handling is wanted). `strategy` is the triangulation strategy
/// the pipeline runs under (used to enumerate the other mesh's triangles
/// for ray parity and to sample face interiors).
#[expect(
    clippy::too_many_arguments,
    reason = "pipeline stage threading fixed pipeline context"
)]
pub(crate) fn classify_patches(
    mesh_a: &Mesh,
    mesh_b: &Mesh,
    graph: &IntersectionGraph,
    outcome_a: &MeshSplitOutcome,
    outcome_b: &MeshSplitOutcome,
    contacts: &[CoplanarContact],
    strategy: FaceTriangulation,
    scratch: &mut super::BooleanScratch,
    diagnostics: &mut BooleanDiagnostics,
) -> PatchClassification {
    let mut classification = PatchClassification::default();
    let mut buffer = core::mem::take(&mut scratch.narrow_face_a);

    let geometry_a = ClassificationGeometry::new(mesh_a, strategy);
    let geometry_b = ClassificationGeometry::new(mesh_b, strategy);
    for (side, geometry, other, outcome) in [
        (MeshSide::A, &geometry_a, &geometry_b, outcome_a),
        (MeshSide::B, &geometry_b, &geometry_a, outcome_b),
    ] {
        let patches = classify_one_side(
            side,
            geometry,
            other,
            graph,
            outcome,
            contacts,
            &mut buffer,
            &mut classification.stats,
            diagnostics,
        );
        match side {
            MeshSide::A => classification.stats.patches_a = patches.len() as u64,
            MeshSide::B => classification.stats.patches_b = patches.len() as u64,
        }
        classification.patches.extend(patches);
    }

    scratch.narrow_face_a = buffer;
    classification.stats.suspect_patches = classification
        .patches
        .iter()
        .filter(|p| p.side == PatchSide::Suspect)
        .count() as u64;
    classification
}

#[expect(
    clippy::too_many_arguments,
    reason = "internal stage threading fixed pipeline context"
)]
fn classify_one_side(
    side: MeshSide,
    geometry: &ClassificationGeometry<'_>,
    other: &ClassificationGeometry<'_>,
    graph: &IntersectionGraph,
    outcome: &MeshSplitOutcome,
    contacts: &[CoplanarContact],
    buffer: &mut Vec<[CornerId; 3]>,
    stats: &mut ClassifyStats,
    diagnostics: &mut BooleanDiagnostics,
) -> Vec<Patch> {
    let mesh = geometry.mesh;
    // --- Coplanar contacts keyed by this side's pre-split face, with the
    // split stage's origin mapping to reach post-split faces.
    let mut contacts_by_face: HashMap<FaceId, Vec<u32>> = HashMap::new();
    for (index, contact) in contacts.iter().enumerate() {
        let key = match side {
            MeshSide::A => contact.face_a,
            MeshSide::B => contact.face_b,
        };
        contacts_by_face
            .entry(key)
            .or_default()
            .push(u32::try_from(index).unwrap_or(u32::MAX));
    }
    // Origins only route coplanar contacts to post-split faces.
    let origins: HashMap<FaceId, FaceId> = if contacts_by_face.is_empty() {
        HashMap::new()
    } else {
        outcome.face_origins.iter().copied().collect()
    };
    // --- Cut edges as sorted mesh-vertex pairs. Every cut or contact edge
    // has both endpoints in `cut_vertices`, so that dense table screens the
    // per-half-edge flood before any pair hashing.
    let mut cut_edges: HashSet<(VertexId, VertexId)> = HashSet::new();
    let mut cut_vertices: SlotTable<()> = SlotTable::default();
    let mut incomplete_cut = false;
    for polyline in &graph.polylines {
        let count = polyline.vertices.len();
        let edges = if polyline.closed {
            count
        } else {
            count.saturating_sub(1)
        };
        for i in 0..edges {
            let p = polyline.vertices[i] as usize;
            let q = polyline.vertices[(i + 1) % count] as usize;
            let (Some(u), Some(v)) = (outcome.graph_vertices[p], outcome.graph_vertices[q]) else {
                // The cut edge never materialized on this side: splitting
                // deferred it, so the cut network is incomplete.
                incomplete_cut = true;
                continue;
            };
            cut_vertices.insert(u.index(), ());
            cut_vertices.insert(v.index(), ());
            if u == v || has_mesh_edge(mesh, u, v) {
                cut_edges.insert(sorted_pair(u, v));
                continue;
            }
            // Splitting realizes a cut that runs exactly along collinear
            // boundary vertices by the existing edges through them. Those
            // edges carry the cut; without them the flood would leak across.
            let Some(path) = star_faces(mesh, u).find_map(|face| boundary_path(mesh, face, u, v))
            else {
                incomplete_cut = true;
                continue;
            };
            for pair in path.windows(2) {
                cut_vertices.insert(pair[1].index(), ());
                cut_edges.insert(sorted_pair(pair[0], pair[1]));
            }
        }
    }
    // Isolated touches do not bound a patch, but their materialized vertices
    // lie exactly on the other operand and are therefore invalid ray origins.
    // Excluding them from `sample_point` lets an otherwise-clear face vertex
    // classify the patch; treating them as cut edges would invent topology
    // for a zero-area contact.
    for &touch in &graph.touch_points {
        if let Some(vertex) = outcome
            .graph_vertices
            .get(touch as usize)
            .copied()
            .flatten()
        {
            cut_vertices.insert(vertex.index(), ());
        }
    }

    // --- Suspect faces: a graph edge attributed solely to a live face on
    // this side whose endpoints do not form a mesh edge means the split
    // stage deferred that face.
    let mut suspect_faces: SlotTable<()> = SlotTable::default();
    if incomplete_cut {
        for edge in &graph.edges {
            let mut faces: Vec<FaceId> = edge
                .crossings
                .iter()
                .map(|&(a, b)| match side {
                    MeshSide::A => a,
                    MeshSide::B => b,
                })
                .collect();
            faces.sort_unstable_by_key(|f| f.index());
            faces.dedup();
            if faces.len() != 1 {
                continue;
            }
            let face = faces[0];
            // Still live means never re-partitioned.
            let live = mesh.face_edge(face).is_some();
            let [p, q] = edge.vertices;
            let materialized = outcome.graph_vertices[p as usize]
                .zip(outcome.graph_vertices[q as usize])
                .is_some_and(|(u, v)| cut_edges.contains(&sorted_pair(u, v)));
            if live && !materialized {
                suspect_faces.insert(face.index(), ());
            }
        }
    }

    // Retain the opposing source-edge carrier for each materialized cut
    // vertex. f32 realization can move a proven boundary crossing a little
    // to either side of its exact pre-split polygon.
    let mut contact_carriers: ContactCarriers = HashMap::new();
    if !contacts.is_empty() {
        for (index, vertex) in graph.vertices.iter().enumerate() {
            let Some(realized) = outcome.graph_vertices[index] else {
                continue;
            };
            let anchor = match side {
                MeshSide::A => vertex.anchor_b,
                MeshSide::B => vertex.anchor_a,
            };
            let endpoints = match anchor {
                super::graph::MeshAnchor::Vertex(v) => Some((v, v)),
                super::graph::MeshAnchor::EdgeSpan(a, b) => Some((a, b)),
                super::graph::MeshAnchor::FaceInterior(_) => None,
            };
            if let Some((a, b)) = endpoints
                && let (Some(a), Some(b)) =
                    (other.mesh.vertex_position(a), other.mesh.vertex_position(b))
            {
                contact_carriers
                    .entry(realized)
                    .or_default()
                    .push((promote(*a), promote(*b)));
            }
        }
    }

    // --- Coplanar membership is also a patch boundary. The contact outline
    // can follow an existing mesh edge, in which case the transversal
    // intersection graph contributes no cut edge there. Classify each face
    // before flooding so contact faces cannot merge with adjacent clear
    // surface faces across that existing edge.
    let faces = &geometry.faces;
    // Without contacts every face is `Clear`: nothing is inherited and no
    // contact boundary exists, so the contact passes visit no faces.
    let contact_faces: &[FaceId] = if contacts_by_face.is_empty() {
        &[]
    } else {
        faces
    };
    let zero_area_faces: Vec<FaceId> = contact_faces
        .iter()
        .enumerate()
        .filter(|&(position, _)| geometry.triangles_at(position).all(triangle_is_flat))
        .map(|(_, &face)| face)
        .collect();
    let mut face_contacts: SlotTable<PatchContact> = SlotTable::default();
    for &face in faces {
        let membership = if contacts_by_face.is_empty() {
            PatchContact::Clear
        } else {
            let origin = origins.get(&face).copied().unwrap_or(face);
            contacts_by_face
                .get(&origin)
                .map_or(PatchContact::Clear, |indices| {
                    face_contact(geometry, face, contacts, indices, side, &contact_carriers)
                })
        };
        face_contacts.insert(face.index(), membership);
    }
    // A split can leave a collinear bookkeeping face exactly on a contact
    // outline. It carries the edge subdivision needed by neighboring faces
    // but has no interior point to classify. Inherit a consistent adjacent
    // contact rather than isolating it as a clear patch and asking ray parity
    // to classify a point on the boundary.
    // Iterate in stable face order to a fixed point: a run of adjacent
    // bookkeeping faces may need the contact verdict to propagate across
    // more than one face. Each pass changes Clear to a terminal verdict, so
    // convergence is bounded by the number of zero-area faces.
    loop {
        let mut changed = false;
        for &face in &zero_area_faces {
            if face_contacts.get(face.index()) != Some(PatchContact::Clear) {
                continue;
            }
            let mut inherited: Option<bool> = None;
            for half_edge in mesh.face_loop(face) {
                let Some(neighbor) = mesh.twin(half_edge).and_then(|twin| mesh.face(twin)) else {
                    continue;
                };
                match face_contacts.get(neighbor.index()) {
                    Some(PatchContact::Contact { opposed }) => match inherited {
                        None => inherited = Some(opposed),
                        Some(seen) if seen == opposed => {}
                        Some(_) => {
                            face_contacts.insert(face.index(), PatchContact::Ambiguous);
                            inherited = None;
                            changed = true;
                            break;
                        }
                    },
                    Some(PatchContact::Ambiguous) => {
                        face_contacts.insert(face.index(), PatchContact::Ambiguous);
                        inherited = None;
                        changed = true;
                        break;
                    }
                    Some(PatchContact::Clear) | None => {}
                }
            }
            if let Some(opposed) = inherited {
                face_contacts.insert(face.index(), PatchContact::Contact { opposed });
                changed = true;
            }
        }
        if !changed {
            break;
        }
    }
    let mut contact_edges: HashSet<(VertexId, VertexId)> = HashSet::new();
    for &face in contact_faces {
        for half_edge in mesh.face_loop(face) {
            let (Some(from), Some(to), Some(twin)) = (
                mesh.from_vertex(half_edge),
                mesh.to_vertex(half_edge),
                mesh.twin(half_edge),
            ) else {
                continue;
            };
            let Some(neighbor) = mesh.face(twin) else {
                continue;
            };
            if neighbor == FaceId::OUTSIDE {
                continue;
            }
            if face_contacts.get(face.index()) != face_contacts.get(neighbor.index()) {
                cut_vertices.insert(from.index(), ());
                cut_vertices.insert(to.index(), ());
                contact_edges.insert(sorted_pair(from, to));
            }
        }
    }

    // --- Flood fill across shared edges, stopping at transversal cuts and
    // coplanar-contact boundaries. The flood visits every corner of the
    // patch once, so it also records the lowest-index vertex off the cut for
    // `sample_point`. Patch face lists are gathered afterwards in face slot
    // order, which is the ascending order the patches promise.
    let mut patch_of: SlotTable<u32> = SlotTable::default();
    let mut patches: Vec<Patch> = Vec::new();
    let mut clear_vertices: Vec<Option<VertexId>> = Vec::new();
    let mut stack = Vec::new();

    for &seed in faces {
        if patch_of.contains(seed.index()) {
            continue;
        }
        let patch_index = u32::try_from(patches.len()).unwrap_or(u32::MAX);
        let mut clear_vertex: Option<VertexId> = None;
        stack.push(seed);
        patch_of.insert(seed.index(), patch_index);
        while let Some(face) = stack.pop() {
            for half_edge in mesh.face_loop(face) {
                let to = mesh.to_vertex(half_edge);
                if let Some(to) = to
                    && !cut_vertices.contains(to.index())
                    && clear_vertex.is_none_or(|best| to.index() < best.index())
                {
                    clear_vertex = Some(to);
                }
                let Some(twin) = mesh.twin(half_edge) else {
                    continue;
                };
                let (Some(from), Some(to)) = (mesh.to_vertex(twin), to) else {
                    continue;
                };
                if cut_vertices.contains(from.index())
                    && cut_vertices.contains(to.index())
                    && (cut_edges.contains(&sorted_pair(from, to))
                        || contact_edges.contains(&sorted_pair(from, to)))
                {
                    continue;
                }
                let Some(neighbor) = mesh.face(twin) else {
                    continue;
                };
                if neighbor == FaceId::OUTSIDE || patch_of.contains(neighbor.index()) {
                    continue;
                }
                patch_of.insert(neighbor.index(), patch_index);
                stack.push(neighbor);
            }
        }
        patches.push(Patch {
            mesh: side,
            faces: Vec::new(),
            side: PatchSide::Suspect, // classified below
        });
        clear_vertices.push(clear_vertex);
    }
    for &face in faces {
        if let Some(patch) = patch_of.get(face.index()) {
            patches[patch as usize].faces.push(face);
        }
    }

    // Promote the opposing corners only when a clear patch needs rays.
    let mut ray_triangles = None;
    // --- Classify each patch.
    for (patch, &clear_vertex) in patches.iter_mut().zip(&clear_vertices) {
        if patch
            .faces
            .iter()
            .any(|f| suspect_faces.contains(f.index()))
        {
            patch.side = PatchSide::Suspect;
            diagnostics.push(BooleanDiagnostic {
                kind: BooleanFailureKind::SplitDeferred,
                a: None,
                b: None,
                detail: "patch borders a face whose split was deferred",
            });
            continue;
        }
        // --- Coplanar contact regions classify by exact 2D containment;
        // their sample points lie on the other mesh, so rays cannot see
        // them. A patch must be entirely contact (consistent normal
        // agreement) or entirely clear — a mix means the contact region
        // was not carved out cleanly, which is typed, not guessed.
        match patch_contact(patch, &face_contacts) {
            PatchContact::Clear => {}
            PatchContact::Contact { opposed } => {
                patch.side = PatchSide::Boundary { opposed };
                continue;
            }
            PatchContact::Ambiguous => {
                patch.side = PatchSide::Suspect;
                diagnostics.push(BooleanDiagnostic {
                    kind: BooleanFailureKind::CoplanarAmbiguity,
                    a: None,
                    b: None,
                    detail: "coplanar contact region is not cleanly separated in this patch",
                });
                continue;
            }
        }
        let sample = sample_point(geometry, patch, clear_vertex);
        stats.ray_tests += 1;
        let triangles = ray_triangles.get_or_insert_with(|| RayTriangles::new(other, buffer));
        match ray_parity(sample, triangles, &mut stats.ray_retries) {
            Some(true) => patch.side = PatchSide::Inside,
            Some(false) => patch.side = PatchSide::Outside,
            None => {
                patch.side = PatchSide::Suspect;
                diagnostics.push(BooleanDiagnostic {
                    kind: BooleanFailureKind::NumericalInstability,
                    a: None,
                    b: None,
                    detail: "ray parity exhausted its direction set",
                });
            }
        }
    }

    patches
}

fn sorted_pair(a: VertexId, b: VertexId) -> (VertexId, VertexId) {
    if a.index() <= b.index() {
        (a, b)
    } else {
        (b, a)
    }
}

/// Whether a patch is a coplanar contact region.
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
enum PatchContact {
    /// No face of the patch lies in a contact region.
    Clear,
    /// Every face lies in a contact region with consistent normal
    /// agreement.
    Contact {
        /// Outward-normal agreement across the contact.
        opposed: bool,
    },
    /// Mixed or undecidable membership; typed suspicion.
    Ambiguous,
}

fn patch_contact(patch: &Patch, face_contacts: &SlotTable<PatchContact>) -> PatchContact {
    let mut contact: Option<bool> = None;
    let mut clear = false;
    for &face in &patch.faces {
        match face_contacts
            .get(face.index())
            .unwrap_or(PatchContact::Clear)
        {
            PatchContact::Clear => clear = true,
            PatchContact::Contact { opposed } => match contact {
                None => contact = Some(opposed),
                Some(seen) if seen == opposed => {}
                Some(_) => return PatchContact::Ambiguous,
            },
            PatchContact::Ambiguous => return PatchContact::Ambiguous,
        }
    }
    match contact {
        Some(_) if clear => PatchContact::Ambiguous,
        Some(opposed) => PatchContact::Contact { opposed },
        None => PatchContact::Clear,
    }
}

type ContactCarriers = HashMap<VertexId, Vec<([f64; 3], [f64; 3])>>;

/// Decides whether one post-split face lies inside a counterpart contact
/// polygon.
///
/// Splitting carves contact regions along their boundary curves, so a
/// face is expected to be entirely inside or entirely outside each
/// contact: a strictly-inside vertex with no strictly-outside vertex is
/// containment, the reverse is clearance, a mix is typed ambiguity. When
/// every vertex sits exactly on the counterpart boundary (a face that
/// coincides with the whole contact region), an interior sample from the
/// face's own triangulation decides — after an exact check that the
/// sample really is interior to the face.
fn face_contact(
    geometry: &ClassificationGeometry<'_>,
    face: FaceId,
    contacts: &[CoplanarContact],
    indices: &[u32],
    side: MeshSide,
    carriers: &ContactCarriers,
) -> PatchContact {
    let first = &contacts[indices[0] as usize];
    let counterpart = |index: u32| match side {
        MeshSide::A => contacts[index as usize].polygon_b.as_slice(),
        MeshSide::B => contacts[index as usize].polygon_a.as_slice(),
    };
    // Adjacent coplanar source faces may partition one continuous contact.
    // Their internal edges are not cuts through the other solid. When those
    // faces form one simple region, classify against its exterior boundary.
    let combined = (indices.len() > 1
        && indices.iter().all(|&i| {
            contacts[i as usize].opposed == first.opposed && contacts[i as usize].axis == first.axis
        }))
    .then(|| joined_contact_boundary(indices.iter().map(|&i| counterpart(i))))
    .flatten();
    let mut contact = None;
    for &index in indices
        .iter()
        .take(if combined.is_some() { 1 } else { indices.len() })
    {
        let entry = &contacts[index as usize];
        let polygon = combined.as_deref().unwrap_or_else(|| counterpart(index));
        let Some(inside) = face_inside_contact(geometry, face, entry.axis, polygon, carriers)
        else {
            return PatchContact::Ambiguous;
        };
        if inside {
            match contact {
                None => contact = Some(entry.opposed),
                Some(seen) if seen == entry.opposed => {}
                Some(_) => return PatchContact::Ambiguous,
            }
        }
    }
    contact.map_or(PatchContact::Clear, |opposed| PatchContact::Contact {
        opposed,
    })
}

/// Cancels shared edges of adjacent face polygons. Accept only one simple
/// boundary; disconnected regions, holes, and branching contacts retain the
/// conservative per-face classification path.
fn joined_contact_boundary<'a>(
    polygons: impl Iterator<Item = &'a [[f64; 2]]>,
) -> Option<Vec<[f64; 2]>> {
    let mut edges = Vec::new();
    for polygon in polygons {
        for i in 0..polygon.len() {
            let edge = (polygon[i], polygon[(i + 1) % polygon.len()]);
            if let Some(index) = edges.iter().position(|&other| other == (edge.1, edge.0)) {
                edges.swap_remove(index);
            } else {
                edges.push(edge);
            }
        }
    }
    let (first, mut next) = edges.pop()?;
    let mut boundary = alloc::vec![first];
    while next != first {
        if boundary.contains(&next) {
            return None;
        }
        boundary.push(next);
        let mut candidates = edges.iter().enumerate().filter(|(_, edge)| edge.0 == next);
        let (index, _) = candidates.next()?;
        if candidates.next().is_some() {
            return None;
        }
        next = edges.swap_remove(index).1;
    }
    (edges.is_empty() && boundary.len() >= 3).then_some(boundary)
}

fn face_inside_contact(
    geometry: &ClassificationGeometry<'_>,
    face: FaceId,
    axis: usize,
    counterpart: &[[f64; 2]],
    carriers: &ContactCarriers,
) -> Option<bool> {
    let mesh = geometry.mesh;
    let mut strictly_inside = 0;
    let mut strictly_outside = 0;
    let mut own_polygon = Vec::new();
    for half_edge in mesh.face_loop(face) {
        let vertex = mesh.to_vertex(half_edge)?;
        let p = mesh.vertex_position(vertex)?;
        let projected = project_point(promote(*p), axis);
        own_polygon.push(projected);
        if carriers.get(&vertex).is_some_and(|edges| {
            edges
                .iter()
                .any(|&(a, b)| carrier_on_boundary(a, b, axis, counterpart))
        }) {
            continue;
        }
        match place_point_in_polygon(projected, counterpart) {
            Placement::Inside => strictly_inside += 1,
            Placement::Outside => strictly_outside += 1,
            Placement::OnBoundary => {}
        }
    }
    if strictly_inside > 0 && strictly_outside > 0 {
        return None;
    }
    if strictly_inside > 0 {
        Some(true)
    } else if strictly_outside > 0 {
        Some(false)
    } else {
        match interior_sample_placement(geometry, face, axis, &own_polygon, counterpart) {
            Some(Placement::Inside) => Some(true),
            Some(Placement::Outside) => Some(false),
            _ => None,
        }
    }
}

/// Places a face-interior sample against the counterpart polygon.
///
/// The sample is the centroid of the face's first non-flat triangle under
/// the pipeline's strategy — the same triangles every other stage treats
/// as the face's authoritative geometry. The centroid is an f64
/// construction, so before trusting it the sample must place strictly
/// inside the face's own projected polygon (exact test); otherwise the
/// configuration is reported as undecidable rather than guessed.
fn interior_sample_placement(
    geometry: &ClassificationGeometry<'_>,
    face: FaceId,
    axis: usize,
    own_polygon: &[[f64; 2]],
    counterpart: &[[f64; 2]],
) -> Option<Placement> {
    for corners in geometry.face_triangles(face) {
        if triangle_is_flat(corners) {
            continue;
        }
        let centroid = project_point(
            [
                (corners[0][0] + corners[1][0] + corners[2][0]) / 3.0,
                (corners[0][1] + corners[1][1] + corners[2][1]) / 3.0,
                (corners[0][2] + corners[1][2] + corners[2][2]) / 3.0,
            ],
            axis,
        );
        if place_point_in_polygon(centroid, own_polygon) != Placement::Inside {
            return None; // Not a trustworthy interior sample.
        }
        return Some(place_point_in_polygon(centroid, counterpart));
    }
    None
}

/// A deterministic sample point for the patch: `clear_vertex`, the
/// lowest-index patch vertex not on the cut curve (exact original geometry),
/// else the centroid of the largest-area triangle across the patch's faces.
///
/// The fallback must stand as far from the cut curve as the patch allows:
/// cut vertices are f32-narrowed constructions, so sliver faces hugging
/// the curve genuinely poke a hair past the other solid's surface, and a
/// sample taken on such a sliver classifies the whole patch by narrowing
/// noise (a through-hole disk patch — every vertex on the cut — once
/// classified Outside this way, leaving the result an open tube). The
/// largest triangle's centroid maximizes clearance deterministically:
/// areas compare in f64 over exactly promoted coordinates, ties keep the
/// first (lowest face, earliest triangle).
fn sample_point(
    geometry: &ClassificationGeometry<'_>,
    patch: &Patch,
    clear_vertex: Option<VertexId>,
) -> [f64; 3] {
    let mesh = geometry.mesh;
    if let Some(vertex) = clear_vertex
        && let Some(p) = mesh.vertex_position(vertex)
    {
        return promote(*p);
    }
    // All patch vertices lie on the cut: sample the centroid of the
    // largest triangle in the patch (patch faces are sorted ascending).
    let mut best_area = -1.0_f64;
    let mut best_centroid = [0.0_f64; 3];
    for &face in &patch.faces {
        for corners in geometry.face_triangles(face) {
            let u = [
                corners[1][0] - corners[0][0],
                corners[1][1] - corners[0][1],
                corners[1][2] - corners[0][2],
            ];
            let v = [
                corners[2][0] - corners[0][0],
                corners[2][1] - corners[0][1],
                corners[2][2] - corners[0][2],
            ];
            let cross = [
                u[1] * v[2] - u[2] * v[1],
                u[2] * v[0] - u[0] * v[2],
                u[0] * v[1] - u[1] * v[0],
            ];
            let area = cross[0] * cross[0] + cross[1] * cross[1] + cross[2] * cross[2];
            if area > best_area {
                best_area = area;
                best_centroid = [
                    (corners[0][0] + corners[1][0] + corners[2][0]) / 3.0,
                    (corners[0][1] + corners[1][1] + corners[2][1]) / 3.0,
                    (corners[0][2] + corners[1][2] + corners[2][2]) / 3.0,
                ];
            }
        }
    }
    best_centroid
}

/// The fixed ray-direction set: mixed-component directions first (least
/// likely to graze axis-aligned geometry), axis-aligned last. Documented
/// order; first non-degenerate ray wins.
const RAY_DIRECTIONS: [[f64; 3]; 8] = [
    [1.0, 0.372, 0.618],
    [0.372, 1.0, 0.618],
    [0.618, 0.372, 1.0],
    [-1.0, 0.531, 0.274],
    [0.274, -1.0, 0.531],
    [1.0, 0.0, 0.0],
    [0.0, 1.0, 0.0],
    [0.0, 0.0, 1.0],
];

/// Authoritative face triangulations shared by the classification consumers
/// of one immutable, post-split operand. Corner IDs keep this cache small;
/// promoted ray coordinates remain lazy. Preserve enumeration order and flat
/// triangles because sampling keeps the first triangle even on zero-area ties.
///
/// The per-face triangle cache is built on first use: only coplanar contacts
/// and the all-cut sampling fallback read it, while rays enumerate the
/// opposing operand directly.
struct ClassificationGeometry<'a> {
    mesh: &'a Mesh,
    strategy: FaceTriangulation,
    faces: Vec<FaceId>,
    triangulation: OnceCell<FaceTriangulations>,
}

/// Per-face triangle ranges (`offsets[i]..offsets[i + 1]` for `faces[i]`)
/// into the enumerated corner triples.
struct FaceTriangulations {
    offsets: Vec<usize>,
    triangles: Vec<[CornerId; 3]>,
}

impl<'a> ClassificationGeometry<'a> {
    fn new(mesh: &'a Mesh, strategy: FaceTriangulation) -> Self {
        Self {
            mesh,
            strategy,
            faces: mesh.faces().collect(),
            triangulation: OnceCell::new(),
        }
    }

    fn triangulation(&self) -> &FaceTriangulations {
        self.triangulation.get_or_init(|| {
            let mut buffer = Vec::new();
            let mut offsets = Vec::with_capacity(self.faces.len() + 1);
            let mut triangles = Vec::new();
            offsets.push(0);
            for &face in &self.faces {
                let _ = self
                    .mesh
                    .face_triangles_into(face, self.strategy, &mut buffer);
                triangles.extend_from_slice(&buffer);
                offsets.push(triangles.len());
            }
            FaceTriangulations { offsets, triangles }
        })
    }

    fn face_triangles(&self, face: FaceId) -> impl Iterator<Item = [[f64; 3]; 3]> + '_ {
        // Live faces enumerate in slot order. Compare the full ID as well so
        // a stale generation never aliases the triangles of a reused slot.
        let range = self
            .faces
            .binary_search_by_key(&face.index(), |face| face.index())
            .ok()
            .filter(|&index| self.faces[index] == face)
            .map_or(0..0, |index| index..index + 1);
        self.positions_in(range)
    }

    /// Triangles of the face at `position` in [`Self::faces`].
    fn triangles_at(&self, position: usize) -> impl Iterator<Item = [[f64; 3]; 3]> + '_ {
        self.positions_in(position..position + 1)
    }

    /// Triangles of the faces at `positions` in [`Self::faces`].
    fn positions_in(
        &self,
        positions: core::ops::Range<usize>,
    ) -> impl Iterator<Item = [[f64; 3]; 3]> + '_ {
        let FaceTriangulations { offsets, triangles } = self.triangulation();
        let range = if positions.is_empty() {
            0..0
        } else {
            offsets[positions.start]..offsets[positions.end]
        };
        triangles[range]
            .iter()
            .filter_map(|&triangle| self.positions(triangle))
    }

    fn positions(&self, triangle: [CornerId; 3]) -> Option<[[f64; 3]; 3]> {
        let mut corners = [[0.0; 3]; 3];
        for (slot, corner) in corners.iter_mut().zip(triangle) {
            *slot = promote(*self.mesh.vertex_position(self.mesh.to_vertex(corner)?)?);
        }
        Some(corners)
    }
}

/// One operand's non-flat triangles, prepared for exact ray parity.
///
/// Each ray first rejects triangles whose bounding box it provably misses,
/// which is exact: [`segment_crosses_triangle`] reports a crossing or a
/// degeneracy only when the closed segment meets the closed triangle. The
/// box test only ever errs toward running the exact test, so parity is
/// unchanged while most triangles cost a few comparisons instead of
/// several exact orientation predicates. Corners stay as stored `f32`
/// positions; promotion to `f64` is exact.
///
/// The first [`RAY_SCAN_LIMIT`] rays scan every box. A cut with more clear
/// patches than that would make classification quadratic, so the triangles
/// are then reordered along a Morton curve under a bounding-box hierarchy
/// once, and later rays visit only the subtrees they can touch. That prunes
/// a scan to the boxes near the ray's path, but a ray still tests every
/// triangle whose box that path crosses. Parity and degeneracy do not depend
/// on the order triangles are visited.
struct RayTriangles {
    triangles: Vec<[[f32; 3]; 3]>,
    /// Vertex bounds of the whole mesh, for the far-point scale.
    vertex_bounds: Option<([f64; 3], [f64; 3])>,
    rays_cast: usize,
    /// Built after [`RAY_SCAN_LIMIT`] rays; empty until then.
    hierarchy: Vec<RayNode>,
}

/// Rays per operand that scan every triangle box before the hierarchy pays
/// for its one-time `O(n log n)` build.
const RAY_SCAN_LIMIT: usize = 8;

/// Triangles per hierarchy leaf.
const RAY_LEAF_TRIANGLES: usize = 4;

/// A hierarchy node over `triangles[start..start + len]`; `right` is the
/// second child of a branch (the first child follows it directly), or zero
/// for a leaf.
#[derive(Copy, Clone, Debug)]
struct RayNode {
    min: [f32; 3],
    max: [f32; 3],
    start: u32,
    len: u32,
    right: u32,
}

impl RayTriangles {
    fn new(geometry: &ClassificationGeometry<'_>, buffer: &mut Vec<[CornerId; 3]>) -> Self {
        let mesh = geometry.mesh;
        let mut triangles = Vec::new();
        for &face in &geometry.faces {
            let _ = mesh.face_triangles_into(face, geometry.strategy, buffer);
            triangles.extend(buffer.iter().filter_map(|&triangle| {
                let mut corners = [[0.0_f32; 3]; 3];
                for (slot, corner) in corners.iter_mut().zip(triangle) {
                    *slot = *mesh.vertex_position(mesh.to_vertex(corner)?)?;
                }
                (!triangle_is_flat(corners.map(promote))).then_some(corners)
            }));
        }
        let mut vertex_bounds: Option<([f64; 3], [f64; 3])> = None;
        for vertex in mesh.vertices() {
            if let Some(p) = mesh.vertex_position(vertex) {
                let p = promote(*p);
                let (min, max) = vertex_bounds.get_or_insert((p, p));
                for axis in 0..3 {
                    min[axis] = min[axis].min(p[axis]);
                    max[axis] = max[axis].max(p[axis]);
                }
            }
        }
        Self {
            triangles,
            vertex_bounds,
            rays_cast: 0,
            hierarchy: Vec::new(),
        }
    }

    /// Visits, until `visit` returns `false`, every triangle whose box the
    /// segment `point + t * delta`, `t` in `[0, 1]`, may touch.
    fn visit_near_segment(
        &mut self,
        segment: &SlabSegment,
        mut visit: impl FnMut(&[[f32; 3]; 3]) -> bool,
    ) {
        self.rays_cast += 1;
        if self.rays_cast > RAY_SCAN_LIMIT && self.hierarchy.is_empty() {
            self.build_hierarchy();
        }
        let mut leaf = |triangles: &[[[f32; 3]; 3]]| {
            triangles.iter().all(|corners| {
                let (min, max) = triangle_box(corners);
                !segment.may_touch(min, max) || visit(corners)
            })
        };
        if self.hierarchy.is_empty() {
            leaf(&self.triangles);
            return;
        }
        let mut stack = alloc::vec![0_u32];
        while let Some(index) = stack.pop() {
            let node = self.hierarchy[index as usize];
            if !segment.may_touch(node.min, node.max) {
                continue;
            }
            if node.right != 0 {
                stack.push(node.right);
                stack.push(index + 1);
            } else if !leaf(&self.triangles[node.start as usize..(node.start + node.len) as usize])
            {
                return;
            }
        }
    }

    fn build_hierarchy(&mut self) {
        super::morton_sort(
            &mut self.triangles,
            centroid,
            RAY_LEAF_TRIANGLES,
            &mut Vec::new(),
            &mut Vec::new(),
        );
        let len = self.triangles.len();
        build_ray_node(&self.triangles, &mut self.hierarchy, 0, len);
    }
    #[cfg(test)]
    fn is_empty(&self) -> bool {
        self.triangles.is_empty()
    }
}

/// A ray segment `point + t * delta`, `t` in `[0, 1]`, prepared for
/// conservative box tests.
struct SlabSegment {
    point: [f64; 3],
    delta: [f64; 3],
    /// `1 / delta` per axis.
    inverse: [f64; 3],
    /// Growth applied to every box; it must dominate the few-ulp rounding of
    /// the slab parameters so a segment touching the unexpanded box is never
    /// rejected.
    margin: f64,
}

impl SlabSegment {
    /// Conservative slab test: `false` only when the segment stays clear of
    /// the box `min..=max` grown by `margin` on every side.
    fn may_touch(&self, min: [f32; 3], max: [f32; 3]) -> bool {
        let mut enter = 0.0_f64;
        let mut exit = 1.0_f64;
        for axis in 0..3 {
            let low = f64::from(min[axis]) - self.margin;
            let high = f64::from(max[axis]) + self.margin;
            let point = self.point[axis];
            if self.delta[axis] == 0.0 {
                if point < low || point > high {
                    return false;
                }
                continue;
            }
            let a = (low - point) * self.inverse[axis];
            let b = (high - point) * self.inverse[axis];
            enter = enter.max(a.min(b));
            exit = exit.min(a.max(b));
            if enter > exit {
                return false;
            }
        }
        true
    }
}

fn triangle_box(corners: &[[f32; 3]; 3]) -> ([f32; 3], [f32; 3]) {
    let mut min = corners[0];
    let mut max = corners[0];
    for corner in &corners[1..] {
        for axis in 0..3 {
            min[axis] = min[axis].min(corner[axis]);
            max[axis] = max[axis].max(corner[axis]);
        }
    }
    (min, max)
}

/// The triangle's centroid, summed in `f64` so that corners near the ends
/// of the `f32` range cannot overflow; the mean of finite corners narrows
/// back to a finite `f32`.
fn centroid(corners: &[[f32; 3]; 3]) -> [f32; 3] {
    let [a, b, c] = corners.map(promote);
    narrow(core::array::from_fn(|axis| {
        (a[axis] + b[axis] + c[axis]) / 3.0
    }))
}

/// Builds the subtree over `triangles[start..start + len]` and returns its
/// node index; children follow their parent in depth-first order.
fn build_ray_node(
    triangles: &[[[f32; 3]; 3]],
    nodes: &mut Vec<RayNode>,
    start: usize,
    len: usize,
) -> u32 {
    let index = u32::try_from(nodes.len()).expect("ray hierarchy fits u32");
    let span = |value: usize| u32::try_from(value).expect("ray hierarchy fits u32");
    nodes.push(RayNode {
        min: [f32::INFINITY; 3],
        max: [f32::NEG_INFINITY; 3],
        start: span(start),
        len: span(len),
        right: 0,
    });
    let (min, max) = if len <= RAY_LEAF_TRIANGLES {
        triangles[start..start + len].iter().map(triangle_box).fold(
            ([f32::INFINITY; 3], [f32::NEG_INFINITY; 3]),
            |(min, max), (low, high)| {
                (
                    core::array::from_fn(|axis| min[axis].min(low[axis])),
                    core::array::from_fn(|axis| max[axis].max(high[axis])),
                )
            },
        )
    } else {
        let half = len / 2;
        let left = build_ray_node(triangles, nodes, start, half) as usize;
        let right = build_ray_node(triangles, nodes, start + half, len - half);
        nodes[index as usize].right = right;
        let (left, right) = (nodes[left], nodes[right as usize]);
        (
            core::array::from_fn(|axis| left.min[axis].min(right.min[axis])),
            core::array::from_fn(|axis| left.max[axis].max(right.max[axis])),
        )
    };
    nodes[index as usize].min = min;
    nodes[index as usize].max = max;
    index
}

/// Exact ray parity of `point` against prepared triangles: `Some(true)` when
/// inside.
///
/// Casts a segment from `point` to a far point beyond the mesh bounds and
/// counts strict triangle crossings with exact [`orient3d`] signs. Any
/// touch or coplanar overlap retries with the next direction; `None` when
/// every direction degenerates.
fn ray_parity(point: [f64; 3], triangles: &mut RayTriangles, retries: &mut u64) -> Option<bool> {
    // Far-point scale from the mesh bounds plus the sample point.
    let (mut min, mut max) = triangles.vertex_bounds.unwrap_or((point, point));
    for axis in 0..3 {
        min[axis] = min[axis].min(point[axis]);
        max[axis] = max[axis].max(point[axis]);
    }
    let diameter = (max[0] - min[0]) + (max[1] - min[1]) + (max[2] - min[2]);
    let scale = 4.0 * diameter.max(1.0);
    // Slab rounding is a few ulps of the largest coordinate involved; this
    // margin exceeds it by many orders of magnitude while still culling.
    let magnitude = (0..3).fold(scale, |acc, axis| {
        acc.max(min[axis].abs()).max(max[axis].abs())
    });
    let margin = magnitude * 1e-9;

    'directions: for direction in RAY_DIRECTIONS {
        let far = [
            point[0] + direction[0] * scale,
            point[1] + direction[1] * scale,
            point[2] + direction[2] * scale,
        ];
        let delta = [far[0] - point[0], far[1] - point[1], far[2] - point[2]];
        let segment = SlabSegment {
            point,
            delta,
            inverse: delta.map(|component| 1.0 / component),
            margin,
        };
        let mut crossings = 0_u64;
        let mut degenerate = false;
        triangles.visit_near_segment(&segment, |corners| {
            match segment_crosses_triangle(point, far, corners.map(promote)) {
                Crossing::Crosses => crossings += 1,
                Crossing::Misses => {}
                Crossing::Degenerate => degenerate = true,
            }
            !degenerate
        });
        if degenerate {
            *retries += 1;
            continue 'directions;
        }
        return Some(crossings % 2 == 1);
    }
    None
}

/// True when the triangle has exactly zero area.
///
/// Corners come from promoted f32 positions, so differences and products
/// are exact in f64 and a true zero cross product compares exactly.
fn triangle_is_flat(t: [[f64; 3]; 3]) -> bool {
    let u = [t[1][0] - t[0][0], t[1][1] - t[0][1], t[1][2] - t[0][2]];
    let v = [t[2][0] - t[0][0], t[2][1] - t[0][1], t[2][2] - t[0][2]];
    let cross = [
        u[1] * v[2] - u[2] * v[1],
        u[2] * v[0] - u[0] * v[2],
        u[0] * v[1] - u[1] * v[0],
    ];
    cross == [0.0, 0.0, 0.0]
}

#[derive(Debug, Eq, PartialEq)]
enum Crossing {
    Crosses,
    Misses,
    Degenerate,
}

/// Exact segment-triangle crossing: strict crossings only.
///
/// An endpoint on the triangle's supporting plane is not automatically a
/// degeneracy: split meshes carry many triangles exactly in the cut
/// planes, and patch samples of touching solids lie in contact planes
/// shared with the other mesh — such points would otherwise degenerate
/// every ray direction. When exactly one endpoint is coplanar and lies
/// strictly outside the triangle (exact in-plane test), the segment only
/// touches the plane where the triangle is not — a miss. An endpoint
/// inside or on the triangle, or a coplanar segment touching it, is a
/// genuine degeneracy (the caller retries a different ray). Strict separation
/// from the triangle remains a miss, including in its supporting plane.
fn segment_crosses_triangle(p: [f64; 3], q: [f64; 3], t: [[f64; 3]; 3]) -> Crossing {
    let sp = orient3d(t[0], t[1], t[2], p);
    let sq = orient3d(t[0], t[1], t[2], q);
    match (sp == Orientation3d::Coplanar, sq == Orientation3d::Coplanar) {
        (true, true) => {
            return if coplanar_segment_misses_triangle(p, q, t) {
                Crossing::Misses
            } else {
                Crossing::Degenerate
            };
        }
        (true, false) => {
            return if point_strictly_outside_triangle(p, t) {
                Crossing::Misses
            } else {
                Crossing::Degenerate
            };
        }
        (false, true) => {
            return if point_strictly_outside_triangle(q, t) {
                Crossing::Misses
            } else {
                Crossing::Degenerate
            };
        }
        (false, false) => {}
    }
    if sp == sq {
        return Crossing::Misses;
    }
    let s1 = orient3d(p, q, t[0], t[1]);
    let s2 = orient3d(p, q, t[1], t[2]);
    let s3 = orient3d(p, q, t[2], t[0]);
    let signs = [s1, s2, s3];
    // Opposing strict signs put the plane intersection outside the triangle,
    // even when another sign is zero on an edge's infinite extension.
    if signs.contains(&Orientation3d::Above) && signs.contains(&Orientation3d::Below) {
        Crossing::Misses
    } else if signs.contains(&Orientation3d::Coplanar) {
        Crossing::Degenerate
    } else {
        Crossing::Crosses
    }
}

/// Exact separating-axis test in the triangle's plane. A segment misses
/// when both endpoints lie beyond one triangle edge, or all three corners
/// lie strictly on one side of the segment's line. Touching is not separation.
fn coplanar_segment_misses_triangle(p: [f64; 3], q: [f64; 3], t: [[f64; 3]; 3]) -> bool {
    let (axis, corners) = project_triangle(t);
    let p = project_point(p, axis);
    let q = project_point(q, axis);
    let interior = orient2d(corners[0], corners[1], corners[2]);
    for i in 0..3 {
        let a = orient2d(corners[i], corners[(i + 1) % 3], p);
        let b = orient2d(corners[i], corners[(i + 1) % 3], q);
        if a != Orientation::Collinear && a != interior && b == a {
            return true;
        }
    }
    let signs = corners.map(|corner| orient2d(p, q, corner));
    signs[0] != Orientation::Collinear && signs[0] == signs[1] && signs[1] == signs[2]
}

/// Exact test that a point in a (non-flat) triangle's plane lies strictly
/// outside the triangle, via [`orient2d`] signs in the dominant-axis
/// projection: strictly outside means on the opposite side of some edge
/// from the triangle's interior.
fn point_strictly_outside_triangle(p: [f64; 3], t: [[f64; 3]; 3]) -> bool {
    let (axis, corners) = project_triangle(t);
    let interior = orient2d(corners[0], corners[1], corners[2]);
    if interior == Orientation::Collinear {
        return false; // Flat in projection; the caller filtered flats.
    }
    (0..3).any(|i| {
        let side = orient2d(corners[i], corners[(i + 1) % 3], project_point(p, axis));
        side != Orientation::Collinear && side != interior
    })
}

fn project_triangle(t: [[f64; 3]; 3]) -> (usize, [[f64; 2]; 3]) {
    let u = [t[1][0] - t[0][0], t[1][1] - t[0][1], t[1][2] - t[0][2]];
    let v = [t[2][0] - t[0][0], t[2][1] - t[0][1], t[2][2] - t[0][2]];
    let normal = [
        u[1] * v[2] - u[2] * v[1],
        u[2] * v[0] - u[0] * v[2],
        u[0] * v[1] - u[1] * v[0],
    ];
    let axis = dominant_axis(normal);
    let corners = [
        project_point(t[0], axis),
        project_point(t[1], axis),
        project_point(t[2], axis),
    ];
    (axis, corners)
}

// Both ends must lie on one boundary segment. A triangulation diagonal with
// endpoints on different boundary edges still crosses the polygon interior.
fn carrier_on_boundary(a: [f64; 3], b: [f64; 3], axis: usize, polygon: &[[f64; 2]]) -> bool {
    let endpoints = [project_point(a, axis), project_point(b, axis)];
    polygon
        .iter()
        .zip(polygon.iter().cycle().skip(1))
        .take(polygon.len())
        .any(|(&p, &q)| {
            endpoints.iter().all(|&v| {
                orient2d(p, q, v) == Orientation::Collinear
                    && (0..2).all(|i| (p[i].min(q[i])..=p[i].max(q[i])).contains(&v[i]))
            })
        })
}

/// Whether a half-edge joins `u` and `v`, found by rotating around `u`.
fn has_mesh_edge(mesh: &Mesh, u: VertexId, v: VertexId) -> bool {
    star(mesh, u).any(|half_edge| mesh.to_vertex(half_edge) == Some(v))
}

/// Outgoing half-edges of `vertex`, rotating from its stored one.
fn star(mesh: &Mesh, vertex: VertexId) -> impl Iterator<Item = exedra_mesh::HalfEdgeId> + '_ {
    let start = mesh.vertex_out(vertex);
    let mut current = start;
    let mut steps = 0;
    core::iter::from_fn(move || {
        let half_edge = current?;
        steps += 1;
        current = mesh
            .twin(half_edge)
            .and_then(|twin| mesh.next(twin))
            .filter(|&next| Some(next) != start && steps < mesh.half_edge_count());
        Some(half_edge)
    })
}

/// Faces around `vertex`.
fn star_faces(mesh: &Mesh, vertex: VertexId) -> impl Iterator<Item = FaceId> + '_ {
    star(mesh, vertex)
        .filter_map(|half_edge| mesh.face(half_edge))
        .filter(|&face| face != FaceId::OUTSIDE)
}

/// The boundary path of `face` from `u` to `v` through exactly collinear
/// corners, the way splitting realizes a cut along existing edges.
fn boundary_path(mesh: &Mesh, face: FaceId, u: VertexId, v: VertexId) -> Option<Vec<VertexId>> {
    let from = promote(*mesh.vertex_position(u)?);
    let to = promote(*mesh.vertex_position(v)?);
    let on_span = |vertex: VertexId| {
        mesh.vertex_position(vertex).is_some_and(|&position| {
            let point = promote(position);
            (0..3).all(|axis| {
                let (low, high) = (from[axis].min(to[axis]), from[axis].max(to[axis]));
                (low..=high).contains(&point[axis])
            }) && [(0, 1), (1, 2), (2, 0)].into_iter().all(|(x, y)| {
                orient2d([from[x], from[y]], [to[x], to[y]], [point[x], point[y]])
                    == Orientation::Collinear
            })
        })
    };
    let corners: Vec<VertexId> = mesh
        .face_loop(face)
        .filter_map(|half_edge| mesh.to_vertex(half_edge))
        .collect();
    let start = corners.iter().position(|&corner| corner == u)?;
    let end = corners.iter().position(|&corner| corner == v)?;
    [1, corners.len() - 1].into_iter().find_map(|step| {
        let mut path = alloc::vec![u];
        let mut index = start;
        loop {
            index = (index + step) % corners.len();
            path.push(corners[index]);
            if index == end {
                return Some(path);
            }
            if !on_span(corners[index]) {
                return None;
            }
        }
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::boolean::coplanar::collect_coplanar_contacts;
    use crate::boolean::graph::build_intersection_graph;
    use crate::boolean::narrow::narrow_phase;
    use crate::boolean::split::split_mesh_along_graph;
    use crate::boolean::{BooleanBvh, BooleanScratch};
    use exedra_mesh::MeshBuilder;

    #[test]
    fn ray_hierarchy_orders_triangles_beside_huge_outliers() {
        // Corners near the ends of the `f32` range must not overflow the
        // centroids that key the ray hierarchy, or every key collapses into
        // one cell and the alternating order below survives into leaves.
        let p127 = f32::from_bits(254 << 23);
        let p104 = f32::from_bits(231 << 23);
        let sliver = |x: f32, width: f32| [[x, 0.0, 0.0], [x + width, 0.0, 0.0], [x, 1.0, 0.0]];
        let mut triangles: Vec<[[f32; 3]; 3]> = (0..64_u8)
            .flat_map(|i| [sliver(f32::from(i), 0.5), sliver(64.0 + f32::from(i), 0.5)])
            .collect();
        triangles.extend([sliver(-p127, p104), sliver(p127, p104)]);
        super::super::morton_sort(
            &mut triangles,
            centroid,
            RAY_LEAF_TRIANGLES,
            &mut Vec::new(),
            &mut Vec::new(),
        );
        let xs: Vec<f32> = triangles.iter().map(|t| t[0][0]).collect();
        assert!(xs.is_sorted(), "{xs:?}");
    }

    fn assert_crossing(p: [f64; 3], q: [f64; 3], t: [[f64; 3]; 3], expected: Crossing) {
        // Endpoint order, winding and dominant projection axis must not change
        // whether a finite segment actually touches the triangle.
        for axis in 0..3 {
            let rotate = |v: [f64; 3]| [v[axis], v[(axis + 1) % 3], v[(axis + 2) % 3]];
            let [a, b, c] = t.map(rotate);
            for triangle in [
                [a, b, c],
                [b, c, a],
                [c, a, b],
                [c, b, a],
                [b, a, c],
                [a, c, b],
            ] {
                for (p, q) in [(rotate(p), rotate(q)), (rotate(q), rotate(p))] {
                    assert_eq!(
                        segment_crosses_triangle(p, q, triangle),
                        expected,
                        "{p:?} -> {q:?}, {triangle:?}"
                    );
                }
            }
        }
    }

    #[test]
    fn boundary_carriers_exclude_interior_diagonals_and_extensions() {
        let polygon = [[0.0, 0.0], [2.0, 0.0], [2.0, 2.0], [0.0, 2.0]];
        assert!(carrier_on_boundary(
            [0.0, 0.0, 0.0],
            [2.0, 0.0, 0.0],
            2,
            &polygon
        ));
        assert!(carrier_on_boundary(
            [1.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            2,
            &polygon
        ));
        assert!(!carrier_on_boundary(
            [0.0, 0.0, 0.0],
            [2.0, 2.0, 0.0],
            2,
            &polygon
        ));
        assert!(!carrier_on_boundary(
            [-1.0, 0.0, 0.0],
            [2.0, 0.0, 0.0],
            2,
            &polygon
        ));
        assert!(!carrier_on_boundary(
            [0.0, 1e-15, 0.0],
            [2.0, 1e-15, 0.0],
            2,
            &polygon
        ));
    }

    #[test]
    fn rays_miss_remote_planes_and_edge_extensions() {
        let triangle = [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]];
        for (p, q) in [
            ([2.0, 0.0, -1.0], [2.0, 0.0, 1.0]),
            ([2.0, 2.0, 0.0], [3.0, 3.0, 0.0]),
            ([-1.0, 0.25, 0.0], [0.25, -1.0, 0.0]),
            ([2.0, 0.0, 0.0], [3.0, 0.0, 0.0]),
            ([2.0, 2.0, 0.0], [2.0, 2.0, 0.0]),
        ] {
            assert_crossing(p, q, triangle, Crossing::Misses);
        }
        for (p, q) in [
            ([0.5, 0.0, -1.0], [0.5, 0.0, 1.0]),
            ([0.0, 0.0, -1.0], [0.0, 0.0, 1.0]),
            ([-1.0, 0.25, 0.0], [1.0, 0.25, 0.0]),
            ([-1.0, 0.0, 0.0], [0.0, 0.0, 0.0]),
            ([0.25, 0.25, 0.0], [0.25, 0.25, 0.0]),
            ([0.25, 0.25, 0.0], [0.25, 0.25, 1.0]),
        ] {
            assert_crossing(p, q, triangle, Crossing::Degenerate);
        }
    }

    #[test]
    fn rays_distinguish_near_edge_crossings_from_misses() {
        // One representable f32 step to either side of an edge is strict
        // geometry, not an epsilon-based graze. Scale across the f32 range.
        for scale in [f64::from(f32::MIN_POSITIVE), 1.0, f64::from(f32::MAX) / 4.0] {
            let triangle = [[0.0; 3], [scale, 0.0, 0.0], [0.0, scale, 0.0]];
            for (x, expected) in [
                (-f64::from(f32::from_bits(1)), Crossing::Misses),
                (0.0, Crossing::Degenerate),
                (f64::from(f32::from_bits(1)), Crossing::Crosses),
            ] {
                assert_crossing(
                    [x, scale / 4.0, -scale],
                    [x, scale / 4.0, scale],
                    triangle,
                    expected,
                );
            }
        }
    }

    #[test]
    fn contact_boundaries_join_only_one_simple_region() {
        let left = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]];
        let right = [[1.0, 0.0], [2.0, 0.0], [2.0, 1.0], [1.0, 1.0]];
        let separate = [[3.0, 0.0], [4.0, 0.0], [4.0, 1.0], [3.0, 1.0]];
        let hole = [[0.25, 0.25], [0.25, 0.75], [0.75, 0.75], [0.75, 0.25]];
        assert!(joined_contact_boundary([left.as_slice(), right.as_slice()].into_iter()).is_some());
        assert!(
            joined_contact_boundary([left.as_slice(), separate.as_slice()].into_iter()).is_none()
        );
        assert!(joined_contact_boundary([left.as_slice(), hole.as_slice()].into_iter()).is_none());
    }

    fn cube(origin: [f32; 3]) -> Mesh {
        let o = origin;
        let positions = [
            [o[0], o[1], o[2]],
            [o[0] + 1.0, o[1], o[2]],
            [o[0] + 1.0, o[1] + 1.0, o[2]],
            [o[0], o[1] + 1.0, o[2]],
            [o[0], o[1], o[2] + 1.0],
            [o[0] + 1.0, o[1], o[2] + 1.0],
            [o[0] + 1.0, o[1] + 1.0, o[2] + 1.0],
            [o[0], o[1] + 1.0, o[2] + 1.0],
        ];
        let faces: [[u32; 4]; 6] = [
            [3, 2, 1, 0],
            [4, 5, 6, 7],
            [0, 1, 5, 4],
            [1, 2, 6, 5],
            [2, 3, 7, 6],
            [3, 0, 4, 7],
        ];
        let mut builder = MeshBuilder::new();
        for p in positions {
            builder.push_vertex(p);
        }
        for face in faces {
            builder.add_face(&face).expect("valid cube face");
        }
        builder.build().expect("valid cube").mesh
    }

    #[test]
    fn prepared_face_samples_keep_triangle_order_on_area_ties() {
        for origin in [[0.0; 3], [8.0, -4.0, 2.0]] {
            let mesh = cube(origin);
            let face = mesh.faces().next().expect("cube face");
            let patch = Patch {
                mesh: MeshSide::A,
                faces: alloc::vec![face],
                side: PatchSide::Suspect,
            };

            for strategy in [FaceTriangulation::Fan, FaceTriangulation::Robust] {
                // Both triangles of this square have equal area. The kernel's
                // first triangle supplies the sample, independently per mesh.
                let triangles = mesh.face_triangles(face, strategy);
                assert_eq!(triangles.len(), 2);
                let corners = triangles[0].map(|corner| {
                    promote(
                        *mesh
                            .vertex_position(mesh.to_vertex(corner).expect("live corner"))
                            .expect("live vertex"),
                    )
                });
                let expected = [0, 1, 2]
                    .map(|axis| (corners[0][axis] + corners[1][axis] + corners[2][axis]) / 3.0);
                let geometry = ClassificationGeometry::new(&mesh, strategy);
                assert_eq!(sample_point(&geometry, &patch, None), expected);
            }
        }
    }

    #[test]
    fn prepared_faces_reject_sentinel_and_stale_generations() {
        let mesh = cube([0.0; 3]);
        let face = mesh.faces().next().expect("cube face");
        let stale = FaceId::new(
            face.index(),
            face.generation().checked_add(1).expect("next generation"),
        );
        let geometry = ClassificationGeometry::new(&mesh, FaceTriangulation::Robust);
        assert_eq!(geometry.face_triangles(face).count(), 2);
        assert_eq!(geometry.face_triangles(stale).count(), 0);
        assert_eq!(geometry.face_triangles(FaceId::OUTSIDE).count(), 0);
    }

    #[test]
    fn coincident_cubes_classify_contacts_without_rays() {
        let mesh_a = cube([0.0; 3]);
        let mesh_b = cube([0.0; 3]);
        for strategy in [FaceTriangulation::Fan, FaceTriangulation::Robust] {
            let mut scratch = BooleanScratch::new();
            let bvh = BooleanBvh::build(&mesh_a, strategy, &mut scratch);
            let mut pairs = Vec::new();
            bvh.query_overlaps(&bvh, &mut scratch, &mut pairs);
            let mut contacts = Vec::new();
            let mut diagnostics = BooleanDiagnostics::default();
            collect_coplanar_contacts(
                &mesh_a,
                &mesh_b,
                &pairs,
                strategy,
                &mut scratch,
                &mut contacts,
                &mut diagnostics,
            );
            let classification = classify_patches(
                &mesh_a,
                &mesh_b,
                &IntersectionGraph::default(),
                &MeshSplitOutcome::default(),
                &MeshSplitOutcome::default(),
                &contacts,
                strategy,
                &mut scratch,
                &mut diagnostics,
            );
            assert!(diagnostics.is_clean(), "{:?}", diagnostics.entries());
            assert_eq!(classification.patches.len(), 2);
            assert!(
                classification
                    .patches
                    .iter()
                    .all(|patch| patch.side == PatchSide::Boundary { opposed: false })
            );
            assert_eq!(classification.stats.ray_tests, 0);
            assert_eq!(classification.stats.ray_retries, 0);
        }
    }

    #[test]
    fn ray_hierarchy_matches_scanning_every_triangle() {
        // Rays past `RAY_SCAN_LIMIT` traverse the lazily built hierarchy. Each
        // answer and retry count must equal a fresh scan of every triangle,
        // including samples on the surface that exhaust their directions.
        let mesh = exedra_testkit::sphere_mesh();
        for strategy in [FaceTriangulation::Fan, FaceTriangulation::Robust] {
            let geometry = ClassificationGeometry::new(&mesh, strategy);
            let mut shared = RayTriangles::new(&geometry, &mut Vec::new());
            let mut surface = mesh
                .vertices()
                .map(|vertex| promote(*mesh.vertex_position(vertex).expect("live vertex")));
            for step in 0..48_u32 {
                let t = f64::from(step) / 48.0;
                let point = if step % 6 == 5 {
                    surface.next().expect("enough surface samples")
                } else {
                    [
                        1.7 * t - 0.85,
                        0.37 - 0.9 * t * t,
                        0.21 * (4.0 * t - 2.0) * t,
                    ]
                };
                let (mut shared_retries, mut fresh_retries) = (0, 0);
                let mut fresh = RayTriangles::new(&geometry, &mut Vec::new());
                assert_eq!(
                    ray_parity(point, &mut shared, &mut shared_retries),
                    ray_parity(point, &mut fresh, &mut fresh_retries),
                    "point {point:?}"
                );
                assert_eq!(shared_retries, fresh_retries, "point {point:?}");
            }
            assert!(!shared.hierarchy.is_empty());
        }
    }

    #[test]
    fn prepared_rays_preserve_membership_and_surface_refusal() {
        let mesh = cube([0.0; 3]);
        for strategy in [FaceTriangulation::Fan, FaceTriangulation::Robust] {
            let geometry = ClassificationGeometry::new(&mesh, strategy);
            let mut triangles = RayTriangles::new(&geometry, &mut Vec::new());
            for (point, expected, expected_retries) in [
                ([0.5, 0.5, 0.5], Some(true), 0),
                ([2.0, 0.5, 0.5], Some(false), 0),
                ([0.0, 0.25, 0.25], None, 8),
                ([0.0, 0.0, 0.0], None, 8),
                ([0.25, 0.75, 0.5], Some(true), 0),
            ] {
                let mut retries = 0;
                assert_eq!(ray_parity(point, &mut triangles, &mut retries), expected);
                assert_eq!(retries, expected_retries);
            }
        }
    }

    #[test]
    fn prepared_rays_ignore_flat_faces_and_handle_empty_meshes() {
        let mut builder = MeshBuilder::new();
        for point in [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0]] {
            builder.push_vertex(point);
        }
        builder
            .add_face(&[0, 1, 2])
            .expect("topologically valid flat face");
        let flat = builder.build().expect("flat triangle").mesh;
        for mesh in [flat, Mesh::new()] {
            for strategy in [FaceTriangulation::Fan, FaceTriangulation::Robust] {
                let geometry = ClassificationGeometry::new(&mesh, strategy);
                let mut triangles = RayTriangles::new(&geometry, &mut Vec::new());
                assert!(triangles.is_empty());
                if let Some(face) = mesh.faces().next() {
                    let patch = Patch {
                        mesh: MeshSide::A,
                        faces: alloc::vec![face],
                        side: PatchSide::Suspect,
                    };
                    // Area eligibility and rays skip the flat face, but a
                    // fallback sample still uses its first zero-area triangle.
                    assert!(geometry.face_triangles(face).all(triangle_is_flat));
                    assert_eq!(sample_point(&geometry, &patch, None), [1.0, 0.0, 0.0]);
                }
                let mut retries = 0;
                assert_eq!(
                    ray_parity([0.0; 3], &mut triangles, &mut retries),
                    Some(false)
                );
                assert_eq!(retries, 0);
            }
        }
    }

    fn classify_two_cubes() -> (PatchClassification, BooleanDiagnostics) {
        let mut mesh_a = cube([0.0, 0.0, 0.0]);
        let mut mesh_b = cube([0.5, 0.5, 0.5]);
        let mut scratch = BooleanScratch::new();
        let strategy = FaceTriangulation::Fan;
        let bvh_a = BooleanBvh::build(&mesh_a, strategy, &mut scratch);
        let bvh_b = BooleanBvh::build(&mesh_b, strategy, &mut scratch);
        let mut pairs = Vec::new();
        bvh_a.query_overlaps(&bvh_b, &mut scratch, &mut pairs);
        let mut segments = Vec::new();
        let mut diagnostics = BooleanDiagnostics::default();
        narrow_phase(
            &mesh_a,
            &mesh_b,
            &pairs,
            strategy,
            &mut scratch,
            &mut segments,
            &mut diagnostics,
        );
        let graph =
            build_intersection_graph(&mesh_a, &mesh_b, &segments, strategy, &mut diagnostics);
        let outcome_a = split_mesh_along_graph(&mut mesh_a, &graph, MeshSide::A, &mut diagnostics);
        let outcome_b = split_mesh_along_graph(&mut mesh_b, &graph, MeshSide::B, &mut diagnostics);
        let classification = classify_patches(
            &mesh_a,
            &mesh_b,
            &graph,
            &outcome_a,
            &outcome_b,
            &[],
            strategy,
            &mut scratch,
            &mut diagnostics,
        );
        (classification, diagnostics)
    }

    #[test]
    fn two_cube_overlap_classifies_inside_and_outside() {
        let (classification, diagnostics) = classify_two_cubes();
        assert!(diagnostics.is_clean(), "{:?}", diagnostics.entries());
        assert!(!classification.any_suspect());

        for side in [MeshSide::A, MeshSide::B] {
            let patches: Vec<&Patch> = classification.of(side).collect();
            assert_eq!(patches.len(), 2, "{side:?}: one inside, one outside");
            let inside: Vec<&&Patch> = patches
                .iter()
                .filter(|p| p.side == PatchSide::Inside)
                .collect();
            let outside: Vec<&&Patch> = patches
                .iter()
                .filter(|p| p.side == PatchSide::Outside)
                .collect();
            assert_eq!(inside.len(), 1, "{side:?}");
            assert_eq!(outside.len(), 1, "{side:?}");
            // The corner-overlap cut: 3 small corner faces inside, the
            // other 6 (3 split remainders + 3 untouched) outside.
            assert_eq!(inside[0].faces.len(), 3, "{side:?}");
            assert_eq!(outside[0].faces.len(), 6, "{side:?}");
        }
    }

    #[test]
    fn classification_is_deterministic() {
        let (first, _) = classify_two_cubes();
        let (second, _) = classify_two_cubes();
        assert_eq!(first, second);
    }

    #[test]
    fn disjoint_meshes_classify_all_outside() {
        let mesh_a = cube([0.0, 0.0, 0.0]);
        let mesh_b = cube([5.0, 5.0, 5.0]);
        let mut scratch = BooleanScratch::new();
        let strategy = FaceTriangulation::Fan;
        let graph = IntersectionGraph::default();
        let outcome_a = MeshSplitOutcome::default();
        let outcome_b = MeshSplitOutcome::default();
        let mut diagnostics = BooleanDiagnostics::default();
        let classification = classify_patches(
            &mesh_a,
            &mesh_b,
            &graph,
            &outcome_a,
            &outcome_b,
            &[],
            strategy,
            &mut scratch,
            &mut diagnostics,
        );
        assert_eq!(classification.patches.len(), 2, "one patch per mesh");
        assert!(
            classification
                .patches
                .iter()
                .all(|p| p.side == PatchSide::Outside)
        );
    }
}
