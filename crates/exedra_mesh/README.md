# exedra_mesh

Structural half-edge mesh kernel.

Texture-coordinate math lives in `uv_mapping`, independent of mesh ownership.
`UvMapping` supports existing coordinates, arbitrary planar frames, signed box
faces, per-face planes, cylindrical, spherical, toroidal and perspective
projections. `UvFrame` supplies the origin and orthonormal image axes; its cross
product supplies the angular/projector axis. Perspective refuses points at or
behind its near depth; it does not clip geometry or test visibility.

`UvTransform` supplies an affine matrix, translation, scale, rotation, pivot,
composition in call order, and bounds fitting with optional aspect preservation.
`rotate_offset_scale` rotates about UV zero, adds offset, then scales each axis.
Coordinates are dimensionless repeats, may leave `[0, 1]`, and are never clamped.
Image resources and samplers belong to consumers.

`map_face_into` reuses caller-owned storage. Angular mapping optionally lifts
coordinates across the largest gap on each face and recovers undefined pole
angles from its defined neighbors. Reports expose seam lifts, pole repairs,
degenerate-normal fallbacks and faces spanning more than half a turn. These
operations do not split topology, unwrap arbitrary surfaces or pack islands.
Linear batches keep validation outside arithmetic loops so the compiler can
vectorize without changing arithmetic order or introducing unsafe code.

`UvSet` selects the primary or secondary corner channel. Mesh authoring uses
`op::set_corner_uvs` for validated, sorted batches: sparse values merge in place,
small updates to authored values use indexed writes, and dense secondary values
write directly. Newly created secondary layers declare interpolating propagation.
Existing layer rules and unmentioned values survive. `SparseLayer::entries`
provides allocation-free ordered inspection. Higher-level selection, preview,
coverage inspection and no-op detection live in `exedra_mesh_ops::uv`.

`weld_positions(&positions, tolerance)` computes connectivity without building
a mesh. Use `remap()[source]` for a canonical index and `representatives()[id]`
for its original row. Iterate `positions()` only when coordinates are needed.
All input rows participate, including unused ones. Each row joins the first
representative within the inclusive radius. A merged row cannot attract later
rows. Zero means exact equality including signed zeros. Positive tolerances use
`f64` distance arithmetic. Non-finite coordinates and invalid tolerances return
errors. Triangle construction shares the distance and ordering rules and
continues to keep non-finite rows distinct.

For a stream of triangle corners, use `PositionIndexer::new(tolerance)`
and keep each index returned by `insert`. Calling `into_positions` releases
the lookup structure and moves out the canonical positions. This avoids
buffering the original corner positions. Existing callers need no changes.

For a flat corner buffer, `IndexedPolygons::new(&points, &counts, &indices)`
checks face counts and source indices without allocating. Pass `view.faces()`
to operations that take a loop iterator. Signed or unsigned buffers stay in
their original representation. A valid layout can still have repeated
vertices, non-manifold edges or inconsistent winding.

Use `view.triangulate(&PrepareParams::default())` to prepare the polygons once.
The returned plan borrows the original arrays. Iterate `plan.triangles()` for
source faces, flat corner offsets and position indices. The existing
`plan.preparation().triangles` uses face-local corner offsets. Both preserve
original row numbering through explicit cleanup.

Call `plan.to_trimesh(normals, Some(uv), &[])` to build render buffers directly.
Supply normals and texture coordinates as `PolygonAttribute` values. Vertex,
face, corner and independently indexed corner data can coexist. Additional
named UV sets go into the third argument. Pair each emitted index triple
with the corresponding source triangle to resolve materials or other attributes.
The operation preserves authored winding and performs no automatic repair.

`partition_faces(&loops, PartitionIndices::Original(positions.len()))` groups
faces by shared undirected edges. Borrow `i32` or `u32` loops without copying
the index buffer. Errors preserve the original index, including its sign,
along with the face and local corner. Use `PartitionIndices::Remapped(weld.remap())`
to compare welded endpoints without rewriting any corners. Each slice from
`components()` lists source face offsets in order, so per-face assignments and
all corner channels still index the original loops. Components are ordered by
first face. Point contacts stay separate. All incidences of an edge connect
regardless of winding. Loops with fewer than three distinct mapped indices
stay isolated. Other loops contribute every non-self edge. For geometric
validation such as collinearity, use `prepare_polygons` separately.

For a position-based check, iterate `indexed_face_quality(&points, &loops)`.
Each source face yields measurements or a local error. Filter on
`quality.compactness()` for a scale-independent selection, then pass the
selected `quality.face` offsets to `FaceCompactor::compact`. Compare
`plane_span` to a fraction of the perimeter to inspect warped polygons.
Both distances use the supplied coordinate system. The span is unavailable
when the area normal vanishes. Zero vector area can also indicate a
self-crossing polygon, so inspect the loop before removing it.

Start a read-only topology check with `indexed_mesh_facts(&loops, indices)`.
It returns counts for the whole input and the first duplicate and split vertex,
even when many faces match. Use the detailed queries below to locate every
occurrence. An invalid index returns an error, never a report of zero defects.
Counts describe connectivity and do not by themselves justify a repair.

A closed tetrahedron with one backward face has three same-direction edges
and one suggested reversal. `facts.has_closed_topology()` stays true.
`facts.winding_flips` counts the suggested faces across consistent patches.
Inspect `first_winding_conflict` when `conflicting_patches` is nonzero.
A contradiction in one patch leaves other suggestions available. For the
full selection, inspect `winding_patches()` on the edge survey. For a strict
edit on original indices, use `repair_indexed_winding`. Neither the closure
check nor agreement between neighbors establishes a solid or an outside.

Use `duplicate_faces` to find rotated and reversed copies before interpreting
edge counts. Two opposite copies of a triangle can look closed in an edge
survey. Each match identifies the first face and its corner aligned with the
later face's first corner. Check material and corner attributes before removing
a copy. Faces with repeated labels, including weld collapses, need separate
inspection.

After review, pass the exact source face offsets to
`FaceRemoval::new(&counts, indices.len(), remove)`. Its `retained_ranges()`
pairs source face and corner ranges in output order. Copy counts and
per-face data with the face ranges, and copy packed indices and per-corner
data with the corner ranges. For indexed attributes, gather the indices
and keep the value table. Update face subsets with `output_face`.
Point indices stay stable even if a point loses its last reference.
Recheck the output because removing a face can open a boundary.

Use `inspect_indexed_edges` with the same loops and `PartitionIndices` for a
read-only survey. Call `counts()` for distinct label pairs by incidence, then
filter `edges()` for complete or bounded selections of source corners. Short
loops and collapsed edges remain visible. Boundary edges can be intentional.
An all-opposite result alone cannot establish a valid solid. This additive
operation leaves existing partition and winding behavior unchanged.

For an open surface, call `report.boundary_paths()` and inspect `paths()`.
Each walk follows single-use edges. A walk stops at a loose end or branch,
even when the two ends coincide. Use `is_loop()` to distinguish a simple
cycle from such a chain. The `labels()` iterator follows the walk, while
`uses` keeps each edge's original direction and outgoing source corner.
The result alone cannot tell whether an opening is intentional.

To find point contacts within a connected sheet, call `report.vertex_fans()`
and filter `vertices()` by `v.fans().len() > 1`. Each fan identifies its
original corners. An ambiguous edge can also split a fan. Check the incident
edge uses before deciding whether the vertex should be split.

To separate point contacts in the original topology, use
`report.split_vertex_fans()`. The result keeps every existing vertex row,
replaces the packed indices and lists the original vertex to copy for
each appended row. Gather vertex attributes with those same copies.
Face and corner attributes keep their order. Apply the result only to
the inspected revision. Reinspect without welding to verify the split.

Splitting refuses remapped surveys and ambiguous edge pairings. Use
`PartitionIndices::Original` with the full vertex count, including
unreferenced rows. A remapped survey remains useful for connectivity
analysis. It cannot identify the original vertex row behind a label.

For a damaged input, use `report.winding_patches()` to preview reversals
across edges used exactly once by each of two faces. Iterate `patches()`
and inspect each patch's `faces` and `flipped_faces`. A contradiction gives
the endpoint labels and both source corners in that patch. Other patches
still have independent answers. Repeated and collapsed edges stay visible in
the original report. A successful patch may contain such edges, so check
those diagnostics separately. For strict whole-input validation of winding
constraints, keep using `repair_indexed_winding`.

`FaceCompactor` borrows packed indices and validates their face counts once.
Reuse it for each slice from `FacePartition::components`, or pass your own face
selection. It emits compact indices in first-use order, source vertex rows,
and source face and corner ranges for gathering attributes. Selection order
and repeated faces are preserved. A point used by multiple components appears
in each output that uses it. Connectivity labels affect the partition only.

Use `source_vertices()` for vertex attributes, `source_faces()` for per-face
attributes, and `source_corner_ranges().flatten()` for each face-varying
attribute, including indexed UV channels. The source rows borrow the compactor
for the duration of the gather. `into_indices()` yields the owned compact
indices. Construct a new compactor whenever the source topology changes.

`indexed_corner_normals(&positions, &loops, &IndexedNormalParams::default())`
returns one unit normal per source corner in flattened loop order, without
building a mesh. It shares `NormalParams` with `Mesh::derive_corner_normals`.
Smoothing crosses only oppositely directed pairs of incident faces. Boundaries,
non-manifold edges and point contacts keep fans separate. Optional `sharp_edges`
flags mark outgoing edges in corner order. Either side can make an edge hard.
Use `vertex_labels: Some(weld.remap())` to match endpoints across split indices
while retaining original geometry and weights. Each face must retain distinct
labels. Undefined face or group normals return errors with source offsets.

For a half-edge mesh with many authored normals, call
`op::reserve_corner_normal_overrides(&mut edit, count)` once before streaming
individual overrides in ascending corner order. This is optional. Existing
batch calls still reserve automatically. A positive reservation creates
the sparse layer if needed and leaves missing corners unauthored.

`repair_indexed_winding` reads borrowed `i32` or `u32` face loops and finds the
fewest faces to reverse for opposite traversal across each shared edge. A tie
keeps the first face in the connected component as authored. Boundary edges
impose no constraints. Repeated and non-manifold edges and contradictory
orientation constraints report original source edge occurrences. Outward
orientation requires a separate decision using geometry.

Importers can run this step before triangulation or mesh construction. For each
offset in `flipped_faces()`, reverse the suffix `[1..]` of the position index
loop and of every corner attribute loop. Face offsets and corner zero then stay
aligned with the original buffers. If undirected edge flags use the start
corner of each edge, reverse their entire loop.

`prepare_polygons` checks indexed polygon soup before topology construction.
It triangulates simple concave faces and returns original face/local corner
offsets for remapping UVs, normals, and material subsets. Distinct collinear
boundary corners survive. Defaults reject coincident consecutive corners,
noncoplanar faces, and degenerate faces; callers can explicitly drop consecutive
coincident corners, project warped faces, or drop degenerate faces, with each
action reported. Index, finite-position, and consecutive-coincidence checks
precede the degenerate policy; wholly collinear loops follow that policy before
simplicity checks, including loops with backtracking or nonconsecutive
coincidences. It never welds positions or falls back to a fan for invalid
nondegenerate projections. A per-face corner limit bounds work: validation and
boundary restoration are quadratic, and shared ear clipping is cubic in the
worst case. Triangles use exact collinearity checks directly; larger polygons'
floating-point Newell and winding sums may conservatively reject valid faces at
extreme dynamic ranges despite exact-sign local predicates. This prepares
geometry only; half-edge construction still enforces its topology constraints.

`prepare_indexed_polygons` applies the same checks to an iterator of borrowed
`i32` or `u32` loops. It reads existing index buffers directly and reports
invalid indices with their original value and face and corner offsets.

Exedra Mesh is the production-capable, `#![no_std]` polygonal mesh core in this
workspace. It owns topology, stable IDs, typed attributes, validation, edit
sessions, explicit compaction, and deterministic render extraction. Higher-level
modeling algorithms live in [`exedra_mesh_ops`](../exedra_mesh_ops/README.md); analytic, implicit, and
primitive generation live in sibling crates.

## Guarantees and Non-goals

Exedra Mesh guarantees deterministic traversal and output for fixed mesh state:
vertices/faces iterate in stable arena slot order, fan triangulation is stable,
and `Mesh::to_trimesh` appends render vertices at first encounter. Stable IDs
carry index + generation so stale handles are rejected after deletion/reuse.

Exedra Mesh does not own scene graphs, materials, units, UI workflows, or exact
CAD surfaces. It also does not compact IDs implicitly; call `Mesh::compact`
when a tombstone-free copy and `Remap` are needed.

`Mesh::to_trimesh_bounded(params, maximum)` refuses before inserting an excess
unique render vertex, including tangent splits. It returns a `RenderVertexLimit`
with the failing stage and a proven required-count lower bound; no partial output
is returned. Successful buffers and counters match uncapped extraction. Vertex
buffer capacity requests respect the limit, while indices, deduplication and
normal/tangent derivation remain separate working storage.

For checks on the actual render buffers, call `TriMesh::validate_geometry()`.
It rejects incomplete or out-of-bounds triangles, nonfinite positions and exactly
zero-area triangles, with the offending buffer index in `TriMeshGeometryError`.
Exact predicates preserve tiny valid triangles and detect collapse at stored
`f32` precision. The check is additive and opt-in; extraction behavior is
unchanged. It does not certify a closed solid, winding, intersections or render
attributes, and empty geometry passes.

Compound Boolean and edge-finishing algorithms live in
[`exedra_mesh_ops`](../exedra_mesh_ops/README.md). See its
[boundary decision](../exedra_mesh_ops/docs/adr-0001-mesh-operation-boundary.md).

## Core Concepts

- **Half-edge topology**: every edge has two directed half-edges. Boundary
  twins are explicit records whose face is `FaceId::OUTSIDE`.
- **Corners**: `CornerId == HalfEdgeId`, so UVs and normal overrides can be
  authored per face corner without splitting topology vertices.
- **Attributes**: vertex, face, half-edge/corner domains with dense required
  layers and sparse authored overlays.
- **Seams and sharpness**: edge-wide tags are stored on the canonical
  half-edge representative for each undirected edge.
- **Render extraction**: `Mesh::to_trimesh` triangulates polygonal faces with a
  stable fan and splits a shared topology vertex into multiple render vertices
  when corner UVs or corner normals differ. `ExtractParams::normals`
  (`NormalsSource`) and `ExtractParams::uvs` (`UvSource`) choose what corners
  without authored data emit. `UvSource::CustomOrBoxProjected { scale }`
  box-projects each unauthored corner on its face's dominant-axis plane with
  the same math as the `uv.box` operator; authored UVs are never overwritten,
  and the default `CustomOnly` keeps the historical zero fallback.
- **Edit sessions**: public mutation goes through `op::*` functions applied to
  an eager `EditSession`; optional `ChangeSet`/`DirtySet` output supports
  incremental consumers.
- **Numeric policy**: `NumericPolicy` centralizes tolerances for geometry
  operations that need near-equality decisions.

## Example

```rust
use exedra_mesh::{BuildParams, ChangeSetBuilder, ExtractParams, Mesh, op};

fn main() -> Result<(), exedra_mesh::BuildError> {
    let mut mesh = Mesh::from_indexed_triangles(
        &[[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
        &[[0, 1, 2]],
        &BuildParams::default(),
    )?;
    let face = mesh.faces().next().expect("triangle face");
    let corner = mesh.face_loop(face).next().expect("triangle corner");

    let mut edit = mesh.edit_with(ChangeSetBuilder::new());
    op::set_corner_uv(&mut edit, corner, [0.0, 0.0]).expect("corner is live");
    let changes = edit.finish();
    assert!(changes.dirty.has_dirty_corners());

    let (triangles, stats) = mesh.to_trimesh(&ExtractParams::default());
    assert_eq!(triangles.indices.len(), 3);
    assert_eq!(stats.triangle_count, 1);
    Ok(())
}
```

## Key APIs

- `Mesh`, `MeshBuilder`, `BuildParams` cover construction and ownership.
  Callers that discard the source mapping can replace `builder.build()?.mesh`
  with `builder.build_mesh()?` to skip allocating edge lists per face.
  Existing `build()` calls retain the full mapping. Both routes preserve
  face regions, edge seams, sharpness and topology checks.
- `VertexId`, `HalfEdgeId`, `CornerId`, `FaceId`: stable handles.
- `Mesh::faces_in_region`: allocation-free selection of live faces by authored
  region, including disconnected faces; unassigned faces use region zero.
- `attr` and `attributes`: built-in and custom typed attribute layers.
- `op`: public kernel mutation surface.
- `EditSession`, `ChangeSet`, `DirtySet`, `PropagatePolicy`: edit hosting and
  change reporting.
- `ExtractParams`, `TriMesh`, `ExtractStats`: render extraction.
- `ExtractAttribute`, `AttributeStream`, `AttributeBuffer`: extra render-vertex
  streams (second UV set, colors, caller-defined data) carried from attribute
  layers, and `TangentUv` for MikkTSpace tangents.
- `NormalsSource`, `UvSource`, `dominant_box_plane`, `project_corner_box`:
  extraction policies and the shared box projection behind `UvSource`.

## Design

- [API surface](https://github.com/forest-rs/exedra/blob/main/crates/exedra_mesh/docs/api-surface.md) — the audited mesh-kernel boundary.
- [Design briefs](https://github.com/forest-rs/exedra/tree/main/crates/exedra_mesh/docs/briefs) — focused decisions on specific topics
  (boundary model, determinism, attribute storage, etc.).
- [ADRs](https://github.com/forest-rs/exedra/tree/main/crates/exedra_mesh/docs) — architectural decision records.

[Changelog](https://github.com/forest-rs/exedra/blob/main/crates/exedra_mesh/CHANGELOG.md)

## Minimum supported Rust version (MSRV)

This crate requires Rust 1.89 or later.

## License

Licensed under either of Apache License 2.0 or MIT license at your
option. See the workspace root for license files.
