<!-- Instructions

This changelog follows the patterns described here: <https://keepachangelog.com/en/>.

Subheadings to categorize changes are `added, changed, deprecated, removed, fixed, security`.

-->

# Changelog

The latest published Exedra Mesh release is [0.1.0](#010-2026-12-10) which was released on 2026-12-10.
You can find its changes [documented below](#010-2026-12-10).

## [Unreleased]

### Added

- `weld_positions` returns both directions of the vertex correspondence and
  iterates canonical positions on demand.
- `partition_faces` accepts borrowed `i32` and `u32` loops and groups original
  face offsets by shared edges using source or remapped vertex indices,
  including on non-manifold inputs.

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

[Unreleased]: https://github.com/forest-rs/exedra/compare/exedra_mesh-v0.1.0...HEAD
[0.1.0]: https://github.com/forest-rs/exedra/releases/tag/exedra_mesh-v0.1.0

[MSRV]: README.md#minimum-supported-rust-version-msrv
