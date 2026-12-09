<!-- Instructions

This changelog follows the patterns described here: <https://keepachangelog.com/en/>.

Subheadings to categorize changes are `added, changed, deprecated, removed, fixed, security`.

-->

# Changelog

Exedra Triangulate has not had a published release yet.

## [Unreleased]

### Added

- Added triangulation of concave polygons with holes using exact-sign
  predicates. Boundary-preserving triangulation retains distinct collinear
  input corners.
- Added constrained-Delaunay edge legalization and refinement with a budget
  for new vertices. Refinement records where each new vertex came from.

[Unreleased]: https://github.com/forest-rs/exedra/compare/HEAD

[MSRV]: README.md#minimum-supported-rust-version-msrv
