<!-- Instructions

This changelog follows the patterns described here: <https://keepachangelog.com/en/>.

Subheadings to categorize changes are `added, changed, deprecated, removed, fixed, security`.

-->

# Changelog

The latest Exedra Mesh release is [0.1.2](#012-2026-12-15).

## [Unreleased]

### Added

- `PositionIndexer` applies the existing weld policy to a stream without storing
  duplicate input rows. The borrowed APIs are unchanged.

- `op::set_corner_normal_overrides` merges sorted authored normals in one batch.
  Existing callers need no changes. UV and normal batches share
  `op::CornerBatchError`. The `op::SetCornerUvsError` name remains available.

- `FaceRemoval` maps retained faces and corners after an explicit selection
  of faces to remove. Existing callers require no changes.

- `indexed_face_quality` measures vector area, edge lengths, compactness
  and plane span on source loops. Existing callers need no changes.

- `IndexedMeshFacts` reports relative winding corrections, conflicting
  patches and closure under the supplied labels. No caller changes are required.
- `indexed_mesh_facts` summarizes edge uses, disconnected fans, repeated
  polygons and excluded loops. Existing callers require no changes.
- `duplicate_faces` identifies repeated polygons, including rotated and
  reversed loops. Existing callers require no changes.
- `IndexedEdges::split_vertex_fans` separates point contacts and reports
  the original vertex rows to duplicate, with unchanged face and corner order.
- `IndexedEdges::boundary_paths` traces boundary loops and chains, preserving
  source corners and identifying loose ends and branches.
- `IndexedEdges::vertex_fans` identifies separate groups of corners around
  each original vertex or remapped label, even within one face component.
- `IndexedEdges::winding_patches` groups faces across unambiguous pairs and
  reports minimum reversals or a conflicting edge for each patch.
- `inspect_indexed_edges` groups source corners by original or remapped edge,
  including repeated and collapsed uses, without building a mesh.
- `prepare_indexed_polygons` checks and triangulates borrowed `i32` and `u32`
  face loops without converting the index buffer. Errors retain the original
  invalid index and its face and corner offsets.
- `indexed_corner_normals` derives source-order corner normals from borrowed
  signed or unsigned polygon loops. Optional sharp-edge flags and vertex labels
  control smoothing without constructing a mesh.
- `repair_indexed_winding` computes the fewest face reversals needed for
  consistent shared-edge winding on borrowed polygon loops. The result keeps
  original face offsets so callers can reverse the same corners in index and
  attribute buffers together before topology construction.
- `FaceCompactor` extracts selected faces from packed indexed loops, with source
  rows for gathering vertex, face and face-varying attributes.

### Changed

- `IndexedEdges` equality now distinguishes original vertex counts and
  remapped surveys because they permit different splits. To compare edge
  incidence alone, compare `edges()` iterators and `short_faces()` instead.

## [0.1.2][] (2026-12-15)

This release has an [MSRV][] of 1.89.

This release replaces [0.1.1](#011-2026-12-15) with identical Rust source.
Users upgrading from 0.1.0 get the welding and face partitioning changes
described below.

## [0.1.1][] (2026-12-15)

**Yanked.** Use 0.1.2 instead. No code changes are required.

This release has an [MSRV][] of 1.89.

### Added

- `weld_positions` returns both directions of the vertex correspondence and
  iterates canonical positions on demand.
- `partition_faces` accepts borrowed `i32` and `u32` loops and groups original
  face offsets by shared edges using source or remapped vertex indices,
  including on non-manifold inputs.

### Changed

- Dirty tracking now uses `invalidation` 0.3.1 internally. The public
  `DirtySet` API is unchanged.

### Fixed

- Triangle welding compares exact coordinates at zero tolerance and uses
  `f64` distance arithmetic otherwise. Marginal matches and extreme scales
  may produce different topology than the old `f32` comparison.

## [0.1.0][] (2026-12-10)

This release has an [MSRV][] of 1.89.

This is the initial release.

### Added

- Added a half-edge mesh with generational IDs, typed attributes and change
  tracking. Polygon-soup preparation records the source face and corner
  for each triangle.
- Added indexed render mesh extraction with corner UVs, authored or derived
  normals and optional tangents. Robust triangulation handles concave faces
  and reports fallbacks.

[Unreleased]: https://github.com/forest-rs/exedra/compare/exedra_mesh-v0.1.2...HEAD
[0.1.2]: https://github.com/forest-rs/exedra/releases/tag/exedra_mesh-v0.1.2
[0.1.1]: https://github.com/forest-rs/exedra/tree/exedra_mesh-v0.1.1
[0.1.0]: https://github.com/forest-rs/exedra/releases/tag/exedra_mesh-v0.1.0

[MSRV]: README.md#minimum-supported-rust-version-msrv
