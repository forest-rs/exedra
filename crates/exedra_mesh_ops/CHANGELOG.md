<!-- Instructions

This changelog follows the patterns described here: <https://keepachangelog.com/en/>.

Subheadings to categorize changes are `added, changed, deprecated, removed, fixed, security`.

-->

# Changelog

The latest published Exedra Mesh Ops release is [0.1.0](#010-2026-12-10) which was released on 2026-12-10.
You can find its changes [documented below](#010-2026-12-10).

## [Unreleased]

### Added

- `measure::PolygonSurface` traces intersection examples back to original
  polygon corners and previews selected face removals in one traversal.
  Existing triangle queries require no changes.

- Added `simplify::simplify_indexed` for oriented triangle surfaces. The
  result keeps input point indices and reports face and corner rows,
  with optional intersection checks. Existing callers need no migration.

- `SurfaceIndex::placed` measures gaps between affine instances in world
  units. `SurfaceIndex::from_owned` retains generated rows without a copy.
  Existing callers need no changes.
- Surface measurement now recovers consistent witnesses when a vertex
  rounds to the same distance as a closer projection onto an edge.

- `SurfaceIndex::sampled_deviation` estimates surface changes in both
  directions with source witnesses, sampling resolution and a shared work
  budget. Existing callers need no migration.

- `measure::SurfaceIndex` accelerates repeated distance queries and
  counts triangle interior intersections with bounded source examples.
  Existing exhaustive queries need no migration.

- Added `measure::surface_distance` for bounded exhaustive triangle-pair
  measurements with two reconstructible witnesses and a contact relation.
  Existing measurement and planar clearance calls require no migration.

## [0.1.0][] (2026-12-10)

This release has an [MSRV][] of 1.89.

This is the initial release.

### Added

- Added face edits, bridges, junctions, solid Booleans, edge rounding,
  sections, transforms and clearance measurements. The default Boolean
  policy reports an error if rounding a cut to `f32` would make the result
  cross itself.
- Added normal and UV authoring and texture-stretch measurements on render
  triangles. Modeling operations track how the result maps to the input.

[Unreleased]: https://github.com/forest-rs/exedra/compare/exedra_mesh_ops-v0.1.0...HEAD
[0.1.0]: https://github.com/forest-rs/exedra/releases/tag/exedra_mesh_ops-v0.1.0

[MSRV]: README.md#minimum-supported-rust-version-msrv
