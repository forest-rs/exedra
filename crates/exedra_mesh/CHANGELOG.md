<!-- Instructions

This changelog follows the patterns described here: <https://keepachangelog.com/en/>.

Subheadings to categorize changes are `added, changed, deprecated, removed, fixed, security`.

-->

# Changelog

Exedra Mesh has not had a published release yet.

## [Unreleased]

### Added

- Added a half-edge mesh with generational IDs, typed attributes and change
  tracking. Polygon-soup preparation records the source face and corner
  for each triangle.
- Added indexed render mesh extraction with corner UVs, authored or derived
  normals and optional tangents. Robust triangulation handles concave faces
  and reports fallbacks.

[Unreleased]: https://github.com/forest-rs/exedra/compare/HEAD

[MSRV]: README.md#minimum-supported-rust-version-msrv
