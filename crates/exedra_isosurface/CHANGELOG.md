<!-- Instructions

This changelog follows the patterns described here: <https://keepachangelog.com/en/>.

Subheadings to categorize changes are `added, changed, deprecated, removed, fixed, security`.

-->

# Changelog

Exedra Isosurface has not had a published release yet.

## [Unreleased]

### Added

- Added surface meshing for implicit fields using restricted Delaunay
  refinement. The mesher protects creases and corners and reports which
  requested conditions it could satisfy.
- Added the `tetrahedralize` module for incremental 3D Delaunay and regular
  tetrahedralization with exact predicates.

[Unreleased]: https://github.com/forest-rs/exedra/compare/HEAD

[MSRV]: README.md#minimum-supported-rust-version-msrv
